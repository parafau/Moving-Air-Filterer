"""
Air Purifier Bot - Flet app (Android and desktop)

Shows the live readings from the mobile air purifier (ESP32) and lets the user
switch the bot on and off. There is no demo data: the dashboard stays empty
until you type the bot's IP address in the "Bot connection" card and tap Connect.

ESP32 <-> app contract (HTTP + JSON, both on the same Wi-Fi/LAN):

  GET  /status  ->  {"pm2_5_ugm3": 42, "temp_c": 29.4, "humidity_pct": 58.0,
                     "fan_speed": "LOW", "nav_mode": "PID_LEFT_WALL", "on": true, ...}
                    fan_speed: OFF | LOW | MEDIUM | HIGH
                    nav_mode:  STANDBY | OFF | PID_* | IT2FLC_* | REFLEX_* | ACTIVE_AIR_SCRUB_STOP
                    When the bot is asleep it only needs to send {"on": false}.
  POST /power   <-  {"on": false}      (false = sleep, true = wake up)

Run on PC:   pip install "flet>=1.0"   then   flet run main.py
Build APK:   flet build apk
"""

import asyncio
import json
import math
import time
import urllib.parse
import urllib.request
from collections import deque
from dataclasses import dataclass
from datetime import datetime
from typing import NamedTuple

import flet as ft

# ----------------------------------------------------------------------------
# Settings
# ----------------------------------------------------------------------------
POLL_SEC = 2          # how often the app asks the bot for new readings
HISTORY_LEN = 30      # number of readings kept for the history chart
CHART_H = 110         # height of the history chart in pixels
RING_MAX = 150        # PM2.5 value where the main ring is full

# Colours
BG, SURFACE, LINE, TRACK = "#EDF2F4", "#FFFFFF", "#DCE5E9", "#E3EBEE"
INK, MUTED = "#10252C", "#5B7480"
BRAND, TINT = "#0E7C86", "#E3F1F2"
GOOD, WARN, BAD = "#2E9E5B", "#E8B923", "#D9453B"


# ----------------------------------------------------------------------------
# Air quality bands (India CPCB PM2.5 categories, ug/m3). The official index
# uses a 24-hour average, so for live readings this is only indicative.
# ----------------------------------------------------------------------------
class Band(NamedTuple):
    upper: float
    label: str
    color: str
    on_color: str
    advice: str


AQ_BANDS = [
    Band(30, "Good", GOOD, "#FFFFFF", "Clean air. Nothing to do."),
    Band(60, "Satisfactory", "#8CC63F", INK, "Fine for most people."),
    Band(90, "Moderate", WARN, INK, "People with asthma or heart conditions may feel discomfort."),
    Band(120, "Poor", "#F08A24", INK, "Long exposure can bother most people."),
    Band(250, "Very poor", BAD, "#FFFFFF", "Breathing problems are likely. Limit time in this room."),
    Band(math.inf, "Severe", "#8E1F3D", "#FFFFFF", "Serious health risk. Leave the room if you can."),
]


def aq_band(pm25: float) -> Band:
    for band in AQ_BANDS:
        if pm25 <= band.upper:
            return band
    return AQ_BANDS[-1]


# What the robot is doing: code -> (title, detail, icon)
ACTIVITIES = {
    "off": ("Bot is asleep", "Sensors paused, waiting for the on command", ft.Icons.POWER_SETTINGS_NEW),
    "idle": ("Monitoring air", "Parked, sensors active", ft.Icons.SENSORS),
    "moving": ("Patrolling", "Following the wall, path is clear", ft.Icons.NAVIGATION),
    "obstacle": ("Avoiding obstacle", "Turning to find a clear path", ft.Icons.ALT_ROUTE),
    "cleaning": ("Cleaning this zone", "Stopped, fan is pulling air through the filter", ft.Icons.AIR),
}

# The firmware reports the fan as a label; these are its approximate duty cycles.
FAN_PCT = {"OFF": 0, "LOW": 45, "MEDIUM": 70, "HIGH": 100}


def activity_from_nav(mode: str) -> str:
    """Firmware nav_mode -> one of the ACTIVITIES keys."""
    mode = mode.upper()
    if mode == "OFF":
        return "off"
    if mode.startswith("ACTIVE_AIR_SCRUB"):
        return "cleaning"
    if mode.startswith(("REFLEX", "IT2FLC")):
        return "obstacle"
    if mode.startswith("PID"):
        return "moving"
    return "idle"


def fan_level(pct: float) -> str:
    if pct <= 0:
        return "Off"
    if pct <= 50:
        return "Low"
    if pct <= 75:
        return "Medium"
    return "High"


# ----------------------------------------------------------------------------
# Data layer: one Reading, and the bot on the LAN
# ----------------------------------------------------------------------------
@dataclass
class Reading:
    pm25: float
    temp_c: float
    humidity: float
    fan_pct: int
    activity: str
    timestamp: datetime
    power: bool = True


class LanDevice:
    """Talks to the real ESP32 over HTTP (see the contract at the top)."""

    def __init__(self, base_url: str):
        self.base = base_url.rstrip("/")

    def _get(self, path: str) -> dict:
        with urllib.request.urlopen(self.base + path, timeout=3) as resp:
            return json.load(resp)

    def _post(self, path: str, payload: dict) -> None:
        req = urllib.request.Request(
            self.base + path, data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"}, method="POST",
        )
        urllib.request.urlopen(req, timeout=3).read()

    async def read(self) -> Reading:
        d = await asyncio.to_thread(self._get, "/status")
        now = datetime.now()
        if not d.get("on", True):  # asleep: there are no sensor values to show
            return Reading(0.0, 0.0, 0.0, 0, "off", now, power=False)
        return Reading(
            pm25=float(d["pm2_5_ugm3"]), temp_c=float(d["temp_c"]),
            humidity=float(d["humidity_pct"]),
            fan_pct=FAN_PCT.get(str(d["fan_speed"]).upper(), 0),
            activity=activity_from_nav(str(d["nav_mode"])), timestamp=now,
        )

    async def set_power(self, on: bool) -> None:
        await asyncio.to_thread(self._post, "/power", {"on": on})


def normalize_url(text: str) -> str | None:
    """'192.168.1.50' or '192.168.1.50:8080' or 'http://...' -> 'http://192.168.1.50'."""
    text = text.strip()
    if not text or any(ch.isspace() for ch in text):
        return None
    if "://" not in text:
        text = "http://" + text
    try:
        parts = urllib.parse.urlparse(text)
        parts.port  # raises ValueError if the port is not a number
    except ValueError:
        return None
    if parts.scheme not in ("http", "https") or not parts.hostname:
        return None
    return f"{parts.scheme}://{parts.netloc}"


# ----------------------------------------------------------------------------
# UI helpers
# ----------------------------------------------------------------------------
def card(content: ft.Control) -> ft.Container:
    return ft.Container(
        content=content, padding=16, bgcolor=SURFACE, border_radius=20,
        border=ft.Border.all(1, LINE),
    )


def stat_tile(icon, label: str, bar: ft.Control | None = None):
    """Small tile: label, big value, optional bar, one line of detail."""
    value = ft.Text("--", size=26, weight=ft.FontWeight.W_600, color=INK)
    detail = ft.Text("--", size=12, color=MUTED)
    rows = [
        ft.Row([ft.Icon(icon, color=BRAND, size=18), ft.Text(label, size=13, color=MUTED)], spacing=6),
        value,
    ]
    if bar is not None:
        rows.append(bar)
    rows.append(detail)
    tile = ft.Container(
        content=ft.Column(rows, spacing=4), expand=True, padding=14,
        bgcolor=SURFACE, border_radius=16, border=ft.Border.all(1, LINE),
    )
    return tile, value, detail


def bar(color: str = BRAND) -> ft.ProgressBar:
    return ft.ProgressBar(value=0, color=color, bgcolor=TRACK)


# ----------------------------------------------------------------------------
# The app
# ----------------------------------------------------------------------------
async def main(page: ft.Page):
    page.title = "Air purifier"
    page.bgcolor = BG
    page.padding = 0
    page.theme_mode = ft.ThemeMode.LIGHT
    page.theme = ft.Theme(color_scheme_seed=BRAND)

    device: LanDevice | None = None  # stays None until the user enters an IP address
    history: deque[Reading] = deque(maxlen=HISTORY_LEN)
    # hold_until: pause syncing the power switch right after the user touches it
    # fails: consecutive failed reads
    ui = {"hold_until": 0.0, "asleep": False, "fails": 0}

    # ---- Header -------------------------------------------------------------
    updated_text = ft.Text("Not connected", size=12, color=MUTED)
    conn_dot = ft.Container(width=8, height=8, border_radius=4, bgcolor=MUTED)
    conn_text = ft.Text("Not connected", size=12, color=INK)
    header = ft.Row(
        [
            ft.Column(
                [ft.Text("Air purifier", size=24, weight=ft.FontWeight.W_700, color=INK), updated_text],
                spacing=2,
            ),
            ft.Container(
                content=ft.Row([conn_dot, conn_text], spacing=6),
                padding=ft.Padding.symmetric(horizontal=10, vertical=6),
                bgcolor=SURFACE, border_radius=20, border=ft.Border.all(1, LINE),
            ),
        ],
        alignment=ft.MainAxisAlignment.SPACE_BETWEEN,
        vertical_alignment=ft.CrossAxisAlignment.CENTER,
    )

    # ---- Bot connection (IP address) ----------------------------------------
    try:
        prefs = ft.SharedPreferences()  # remembers the last IP that worked
        page.services.append(prefs)
    except Exception:
        prefs = None

    ip_field = ft.TextField(
        label="Bot IP address", hint_text="192.168.1.50", value="",
        prefix_icon=ft.Icons.ROUTER, keyboard_type=ft.KeyboardType.URL,
        dense=True, border_radius=12, border_color=LINE, focused_border_color=BRAND,
        expand=True,
    )
    connect_btn = ft.Button("Connect", bgcolor=BRAND, color="#FFFFFF")
    conn_hint = ft.Text("", size=12, color=MUTED)
    conn_card = card(
        ft.Column(
            [
                ft.Text("Bot connection", size=16, weight=ft.FontWeight.W_600, color=INK),
                ft.Text("The phone and the bot must be on the same Wi-Fi.", size=12, color=MUTED),
                ft.Row([ip_field, connect_btn], spacing=8, vertical_alignment=ft.CrossAxisAlignment.START),
                conn_hint,
            ],
            spacing=8,
        )
    )

    # ---- Bot power switch ---------------------------------------------------
    def hint_for_power(on: bool) -> str:
        return ("On: the bot drives and cleans by itself."
                if on else "Off: asleep. Sensors, motors and fan are stopped.")

    power_hint = ft.Text("Connect to the bot to use the switch.", size=12, color=MUTED)

    async def on_power_change(e):
        on = bool(e.control.value)
        ui["hold_until"] = time.monotonic() + 3  # don't let a stale reading flip the switch back
        power_hint.value = hint_for_power(on)
        show_asleep(waking=on)
        page.update()
        try:
            await device.set_power(on)
        except Exception:
            power_switch.value = not on
            power_hint.value = "Couldn't reach the bot. Try again."
        page.update()

    power_switch = ft.Switch(value=False, disabled=True, active_color=BRAND, on_change=on_power_change)
    power_card = card(
        ft.Row(
            [
                ft.Container(
                    width=48, height=48, border_radius=24, bgcolor=TINT, alignment=ft.Alignment(0, 0),
                    content=ft.Icon(ft.Icons.POWER_SETTINGS_NEW, color=BRAND, size=26),
                ),
                ft.Column(
                    [ft.Text("Bot power", size=16, weight=ft.FontWeight.W_600, color=INK), power_hint],
                    spacing=2, expand=True,
                ),
                power_switch,
            ],
            spacing=14, vertical_alignment=ft.CrossAxisAlignment.CENTER,
        )
    )

    # ---- PM2.5 ring + air quality status -----------------------------------
    ring = ft.ProgressRing(value=0, width=190, height=190, stroke_width=12, color=GOOD, bgcolor=TRACK)
    pm_value = ft.Text("--", size=48, weight=ft.FontWeight.W_700, color=INK)
    ring_stack = ft.Stack(
        width=190, height=190,
        controls=[
            ring,
            ft.Container(
                width=190, height=190, alignment=ft.Alignment(0, 0),
                content=ft.Column(
                    [
                        ft.Text("PM2.5", size=13, color=MUTED),
                        pm_value,
                        ft.Text("µg/m³", size=13, color=MUTED),
                    ],
                    spacing=0, alignment=ft.MainAxisAlignment.CENTER,
                    horizontal_alignment=ft.CrossAxisAlignment.CENTER,
                ),
            ),
        ],
    )
    status_text = ft.Text("--", size=15, weight=ft.FontWeight.W_600)
    status_pill = ft.Container(
        content=status_text, padding=ft.Padding.symmetric(horizontal=16, vertical=6),
        border_radius=20, bgcolor=TRACK,
    )
    advice_text = ft.Text("", size=14, color=MUTED, text_align=ft.TextAlign.CENTER)
    hero_card = card(
        ft.Column(
            [ring_stack, status_pill, advice_text],
            horizontal_alignment=ft.CrossAxisAlignment.CENTER, spacing=12,
        )
    )

    # ---- Current activity ---------------------------------------------------
    activity_icon = ft.Container(
        width=48, height=48, border_radius=24, bgcolor=TINT, alignment=ft.Alignment(0, 0),
        content=ft.Icon(ft.Icons.SENSORS, color=BRAND, size=26),
    )
    activity_title = ft.Text("--", size=17, weight=ft.FontWeight.W_600, color=INK)
    activity_detail = ft.Text("", size=13, color=MUTED)
    activity_card = card(
        ft.Row(
            [
                activity_icon,
                ft.Column(
                    [ft.Text("Current activity", size=12, color=MUTED), activity_title, activity_detail],
                    spacing=2, expand=True,
                ),
            ],
            spacing=14,
        )
    )

    # ---- Stat tiles: temperature, humidity, fan speed ------------------------
    temp_tile, temp_value, temp_detail = stat_tile(ft.Icons.THERMOSTAT, "Temperature")
    hum_tile, hum_value, hum_detail = stat_tile(ft.Icons.WATER_DROP, "Humidity")
    fan_bar = bar(BRAND)
    fan_tile, fan_value, fan_detail = stat_tile(ft.Icons.AIR, "Fan speed", fan_bar)

    # ---- Air quality history ------------------------------------------------
    hist_bars = ft.Row(spacing=2, height=CHART_H, vertical_alignment=ft.CrossAxisAlignment.END)
    hist_from = ft.Text("", size=11, color=MUTED)
    hist_to = ft.Text("", size=11, color=MUTED)
    hist_low = ft.Text("", size=13, color=INK)
    hist_avg = ft.Text("", size=13, color=INK)
    hist_high = ft.Text("", size=13, color=INK)
    history_card = card(
        ft.Column(
            [
                ft.Text("Air quality history", size=16, weight=ft.FontWeight.W_600, color=INK),
                ft.Text("PM2.5 in µg/m³. Bar colour shows the air quality status.", size=12, color=MUTED),
                hist_bars,
                ft.Row([hist_from, hist_to], alignment=ft.MainAxisAlignment.SPACE_BETWEEN),
                ft.Row([hist_low, hist_avg, hist_high], alignment=ft.MainAxisAlignment.SPACE_BETWEEN),
            ],
            spacing=8,
        )
    )

    # ---- Rendering ----------------------------------------------------------
    def set_connection(state: str):
        """state: none | connecting | online | offline"""
        if state == "online":
            conn_dot.bgcolor, conn_text.value = GOOD, "Connected"
            conn_hint.value = f"Connected to {device.base}"
        elif state == "connecting":
            conn_dot.bgcolor, conn_text.value = WARN, "Connecting…"
            conn_hint.value = f"Connecting to {device.base}…"
        elif state == "offline":
            conn_dot.bgcolor, conn_text.value = BAD, "Offline, retrying"
            conn_hint.value = (f"Can't get data from {device.base}. Check the IP address and "
                               "that the phone is on the same Wi-Fi.")
        else:
            conn_dot.bgcolor, conn_text.value = MUTED, "Not connected"
            conn_hint.value = "Enter the bot's IP address and tap Connect."

    def blank_values():
        for value, d in ((temp_value, temp_detail), (hum_value, hum_detail), (fan_value, fan_detail)):
            value.value, d.value = "--", "--"
        fan_bar.value = 0

    def show_blank(status: str, advice: str, updated: str):
        """No live values to show (not connected, connecting, or offline)."""
        ui["asleep"] = False
        ring.value, ring.color = 0, TRACK
        pm_value.value = "--"
        status_pill.bgcolor = TRACK
        status_text.value, status_text.color = status, MUTED
        advice_text.value = advice
        updated_text.value = updated
        activity_title.value, activity_detail.value = "--", ""
        activity_icon.content = ft.Icon(ft.Icons.SENSORS, color=BRAND, size=26)
        blank_values()
        render_history()

    def show_asleep(waking: bool = False):
        """Sleep screen: no sensor values, just the power state."""
        ui["asleep"] = True
        ring.value, ring.color = 0, TRACK
        pm_value.value = "--"
        status_pill.bgcolor = TRACK
        status_text.value, status_text.color = ("Waking up…" if waking else "Asleep"), MUTED
        advice_text.value = ("Waiting for the first readings." if waking
                             else "Sensors are paused. Switch the bot on to wake it up.")
        updated_text.value = "Waking up…" if waking else "Bot is off"
        title, detail, icon = ACTIVITIES["off"]
        if waking:
            title, detail = "Waking up", "Starting sensors and motors"
        activity_title.value, activity_detail.value = title, detail
        activity_icon.content = ft.Icon(icon, color=BRAND, size=26)
        for value, d in ((temp_value, temp_detail), (hum_value, hum_detail), (fan_value, fan_detail)):
            value.value, d.value = "--", "Asleep"
        fan_bar.value = 0
        render_history()

    def render_history():
        points = list(history)
        if ui["asleep"]:
            hist_bars.controls = []
            hist_from.value = hist_to.value = ""
            hist_low.value, hist_avg.value, hist_high.value = "Readings paused while the bot is asleep", "", ""
            return
        if not points:
            hist_bars.controls = []
            hist_from.value = hist_to.value = ""
            hist_low.value, hist_avg.value, hist_high.value = "No readings yet", "", ""
            return
        values = [p.pm25 for p in points]
        top = max(90.0, max(values) * 1.1)
        hist_bars.controls = [
            ft.Container(
                expand=True, height=max(4.0, v / top * CHART_H), bgcolor=aq_band(v).color,
                border_radius=3, tooltip=f"{p.timestamp:%H:%M:%S} · {v:.0f} µg/m³",
            )
            for p, v in zip(points, values)
        ]
        hist_from.value = f"{points[0].timestamp:%H:%M:%S}"
        hist_to.value = f"{points[-1].timestamp:%H:%M:%S}"
        hist_low.value = f"Low {min(values):.0f}"
        hist_avg.value = f"Average {sum(values) / len(values):.0f}"
        hist_high.value = f"High {max(values):.0f}"

    def render(r: Reading):
        # The switch follows the bot, unless the user just flipped it
        if time.monotonic() >= ui["hold_until"]:
            power_switch.value = r.power
            power_hint.value = hint_for_power(r.power)

        # Asleep (or still waking): show no sensor values
        if not (power_switch.value and r.power):
            show_asleep(waking=bool(power_switch.value))
            return
        ui["asleep"] = False

        # Air quality
        band = aq_band(r.pm25)
        ring.value = min(r.pm25 / RING_MAX, 1.0)
        ring.color = band.color
        pm_value.value = f"{r.pm25:.0f}"
        status_pill.bgcolor = band.color
        status_text.value, status_text.color = band.label, band.on_color
        advice_text.value = band.advice
        updated_text.value = f"Updated {r.timestamp:%H:%M:%S}"

        # Activity
        title, detail, icon = ACTIVITIES.get(r.activity, (r.activity.capitalize(), "", ft.Icons.SENSORS))
        activity_title.value, activity_detail.value = title, detail
        activity_icon.content = ft.Icon(icon, color=BRAND, size=26)

        # Tiles
        temp_value.value = f"{r.temp_c:.1f} °C"
        temp_detail.value = "Cool" if r.temp_c < 20 else "Comfortable" if r.temp_c <= 30 else "Warm"
        hum_value.value = f"{r.humidity:.0f} %"
        hum_detail.value = "Dry" if r.humidity < 40 else "Comfortable" if r.humidity <= 60 else "Humid"
        fan_value.value = f"{r.fan_pct} %"
        fan_bar.value = r.fan_pct / 100
        fan_detail.value = f"{fan_level(r.fan_pct)} · auto"

        render_history()

    async def poll_once() -> bool:
        dev = device
        if dev is None:
            return False
        try:
            reading = await dev.read()
        except Exception:
            reading = None
        if dev is not device:
            return False  # the user entered another IP while we were waiting

        if reading is None:
            ui["fails"] += 1
            set_connection("offline")
            # Never leave old numbers on screen as if they were live
            if ui["fails"] >= 2 or not history:
                show_blank("No connection", "Can't reach the bot. Check the IP address and Wi-Fi.", "Offline")
        else:
            ui["fails"] = 0
            set_connection("online")
            if reading.power and power_switch.value:
                history.append(reading)
            render(reading)
        page.update()
        return reading is not None

    async def poll_loop():
        while True:
            await poll_once()
            await asyncio.sleep(POLL_SEC)

    async def on_connect(e=None):
        nonlocal device
        url = normalize_url(ip_field.value or "")
        if url is None:
            ip_field.error = "Enter an IP address like 192.168.1.50"
            page.update()
            return
        ip_field.error = None
        device = LanDevice(url)
        history.clear()
        ui["hold_until"], ui["fails"] = 0.0, 0
        power_switch.disabled = False
        set_connection("connecting")
        show_blank("Connecting…", "Waiting for the first reading from the bot.", "Connecting…")
        page.update()
        if await poll_once() and prefs is not None:
            try:
                await asyncio.wait_for(prefs.set("bot_ip", ip_field.value.strip()), 2)
            except Exception:
                pass  # not being able to remember the IP is not worth an error

    ip_field.on_submit = on_connect
    connect_btn.on_click = on_connect

    async def connect_to_saved_ip():
        # reconnect to the last IP that worked, if there is one
        if prefs is None:
            return
        try:
            saved = await asyncio.wait_for(prefs.get("bot_ip"), 2)
        except Exception:
            return
        if saved and not ip_field.value:
            ip_field.value = str(saved)
            page.update()
            await on_connect()

    # ---- Layout -------------------------------------------------------------
    set_connection("none")
    show_blank("Not connected", "Enter the bot's IP address above and tap Connect.", "Not connected")
    page.add(
        ft.SafeArea(
            expand=True,
            content=ft.Column(
                expand=True, scroll=ft.ScrollMode.AUTO,
                controls=[
                    ft.Container(
                        padding=16,
                        content=ft.Column(
                            [
                                header,
                                conn_card,
                                power_card,
                                hero_card,
                                activity_card,
                                ft.Row([temp_tile, hum_tile], spacing=12),
                                ft.Row([fan_tile], spacing=12),
                                history_card,
                            ],
                            spacing=12,
                            horizontal_alignment=ft.CrossAxisAlignment.STRETCH,
                        ),
                    )
                ],
            ),
        )
    )
    page.run_task(poll_loop)
    page.run_task(connect_to_saved_ip)


if __name__ == "__main__":
    ft.run(main)