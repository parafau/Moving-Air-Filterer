"""
Air Purifier Bot - Flet app (Android and desktop)

Shows the readings from the mobile air purifier (ESP32) and lets the user
switch the bot on and off. For now the readings are simulated (USE_DUMMY_DATA = True).
When the ESP32 firmware is ready, set USE_DUMMY_DATA = False and put the
board's IP address in ESP32_URL.

Planned ESP32 <-> app contract (HTTP + JSON, both on the same Wi-Fi/LAN):

  GET  /status   ->  {"pm25": 42.0, "temp": 29.4, "humidity": 58, "fan": 35,
                      "activity": "cleaning", "manual": false, "on": true}
                     activity: off | idle | moving | obstacle | cleaning
                     When the bot is asleep it only needs to send {"on": false}.
  POST /fan      <-  {"manual": true, "speed": 60}        (speed 0-100)
  POST /power    <-  {"on": false}                        (false = sleep, true = wake up)

Run on PC:   pip install "flet>=1.0"   then   flet run main.py
Build APK:   flet build apk
"""

import asyncio
import json
import math
import random
import time
import urllib.request
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timedelta
from typing import NamedTuple

import flet as ft

# ----------------------------------------------------------------------------
# Settings
# ----------------------------------------------------------------------------
USE_DUMMY_DATA = True              # False -> talk to the real ESP32 over LAN
ESP32_URL = "http://192.168.1.50"  # ESP32 IP address (used when dummy is off)
POLL_SEC = 2                       # how often the app asks for new readings
HISTORY_LEN = 30                   # number of readings kept for the history chart
PM_THRESHOLD = 30                  # auto mode: fan stays off at or below this PM2.5
CHART_H = 110                      # height of the history chart in pixels
RING_MAX = 150                     # PM2.5 value where the main ring is full

# Demo air model (USE_DUMMY_DATA = True): a typical indoor room
DEMO_BASELINE = 25                 # PM2.5 the room settles at with no activity
DEMO_SPIKE_CHANCE = 0.02           # chance per reading of a dust event (cooking, sweeping)
DEMO_SPIKE_RANGE = (15, 45)        # size of a dust event in ug/m3
DEMO_FLOOR = 8                     # the fan can't clean the air below this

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
    "moving": ("Moving to polluted zone", "Path is clear", ft.Icons.NAVIGATION),
    "obstacle": ("Obstacle ahead", "Turning to find a clear path", ft.Icons.ALT_ROUTE),
    "cleaning": ("Cleaning this zone", "Fan is pulling air through the filter", ft.Icons.AIR),
}


def fan_level(pct: float) -> str:
    if pct <= 0:
        return "Off"
    if pct <= 40:
        return "Low"
    if pct <= 70:
        return "Medium"
    return "High"


def speed_label(pct: float) -> str:
    return "Off" if pct <= 0 else f"{int(pct)}% · {fan_level(pct)}"


# ----------------------------------------------------------------------------
# Data layer: one Reading, and two interchangeable "devices"
# ----------------------------------------------------------------------------
@dataclass
class Reading:
    pm25: float
    temp_c: float
    humidity: float
    fan_pct: int
    activity: str
    manual: bool
    timestamp: datetime
    power: bool = True


class DummyDevice:
    """Pretends to be the ESP32 so the app can be demoed without hardware."""

    CYCLE = ["moving"] * 3 + ["obstacle"] + ["moving"] * 2 + ["cleaning"] * 6

    def __init__(self):
        self.pm, self.temp, self.hum = float(DEMO_BASELINE), 29.5, 58.0
        self.manual, self.manual_speed = False, 50
        self.power, self.phase = True, 0

    def _auto_fan(self) -> int:
        if self.pm <= PM_THRESHOLD:
            return 0
        if self.pm <= 60:
            return 35
        if self.pm <= 120:
            return 65
        return 100

    def step(self, ts: datetime | None = None) -> Reading:
        # Activity (when the bot is off, the fan and motors are stopped)
        if not self.power:
            fan, activity = 0, "off"
        else:
            fan = self.manual_speed if self.manual else self._auto_fan()
            if fan == 0:
                activity = "idle"
            else:
                activity = self.CYCLE[self.phase % len(self.CYCLE)]
                self.phase += 1

        if self.power:  # asleep: the sensors are off, so nothing changes
            # Air: drifts back to the indoor baseline, a dust event now and then,
            # and the fan cleans it down while it runs
            drift = 0.03 * (DEMO_BASELINE - self.pm)
            noise = random.uniform(-1.0, 1.0)
            spike = random.uniform(*DEMO_SPIKE_RANGE) if random.random() < DEMO_SPIKE_CHANCE else 0.0
            removal = 0.10 * fan / 100 * max(0.0, self.pm - DEMO_FLOOR)
            self.pm = min(300.0, max(float(DEMO_FLOOR), self.pm + drift + noise + spike - removal))

            self.temp = min(33.0, max(25.0, self.temp + random.uniform(-0.1, 0.1)))
            self.hum = min(75.0, max(40.0, self.hum + random.uniform(-0.4, 0.4)))

        return Reading(
            pm25=self.pm, temp_c=self.temp, humidity=self.hum, fan_pct=fan,
            activity=activity, manual=self.manual,
            timestamp=ts or datetime.now(), power=self.power,
        )

    def prefill(self, n: int) -> list[Reading]:
        now = datetime.now()
        return [self.step(now - timedelta(seconds=POLL_SEC * (n - i))) for i in range(n)]

    async def read(self) -> Reading:
        return self.step()

    async def set_fan(self, manual: bool, speed: int) -> None:
        self.manual, self.manual_speed = manual, speed

    async def set_power(self, on: bool) -> None:
        self.power = on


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

    def prefill(self, n: int) -> list[Reading]:
        return []

    async def read(self) -> Reading:
        d = await asyncio.to_thread(self._get, "/status")
        if not d.get("on", True):  # asleep: no sensor values to read
            return Reading(0.0, 0.0, 0.0, 0, "off", False, datetime.now(), power=False)
        return Reading(
            pm25=float(d["pm25"]), temp_c=float(d["temp"]), humidity=float(d["humidity"]),
            fan_pct=int(d["fan"]), activity=str(d["activity"]),
            manual=bool(d.get("manual", False)), timestamp=datetime.now(),
            power=bool(d.get("on", True)),
        )

    async def set_fan(self, manual: bool, speed: int) -> None:
        await asyncio.to_thread(self._post, "/fan", {"manual": manual, "speed": speed})

    async def set_power(self, on: bool) -> None:
        await asyncio.to_thread(self._post, "/power", {"on": on})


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

    device = DummyDevice() if USE_DUMMY_DATA else LanDevice(ESP32_URL)
    history: deque[Reading] = deque(device.prefill(HISTORY_LEN), maxlen=HISTORY_LEN)
    ui = {"hold_until": 0.0, "asleep": False}  # hold_until: pause syncing the controls right after the user touches them

    # ---- Header -------------------------------------------------------------
    updated_text = ft.Text("Waiting for data…", size=12, color=MUTED)
    conn_dot = ft.Container(width=8, height=8, border_radius=4, bgcolor=WARN)
    conn_text = ft.Text("Demo data", size=12, color=INK)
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

    # ---- Bot power switch ---------------------------------------------------
    def hint_for_power(on: bool) -> str:
        return ("On: the bot drives and cleans by itself."
                if on else "Off: asleep. Sensors, motors and fan are stopped.")

    power_hint = ft.Text(hint_for_power(True), size=12, color=MUTED)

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

    power_switch = ft.Switch(value=True, active_color=BRAND, on_change=on_power_change)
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
        border_radius=20, bgcolor=GOOD,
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
    # fan_bar = bar(BRAND)  fan speed comment
    # fan_tile, fan_value, fan_detail = stat_tile(ft.Icons.AIR, "Fan speed", fan_bar)  fan speed comment

    # # ---- Fan control --------------------------------------------------------
    # def hint_for(manual: bool) -> str:
    #     return ("Manual: the purifier keeps the speed you set."
    #             if manual else "Auto: the purifier sets the fan from the PM2.5 level.")

    # fan_hint = ft.Text(hint_for(False), size=12, color=MUTED)
    # speed_text = ft.Text("Off", size=15, weight=ft.FontWeight.W_600, color=INK)

    # async def send_fan(manual: bool, speed: int):
    #     ui["hold_until"] = time.monotonic() + 3
    #     try:
    #         await device.set_fan(manual, speed)
    #         fan_hint.value = hint_for(manual)
    #     except Exception:
    #         fan_hint.value = "Couldn't reach the purifier. Try again."
    #     page.update()

    # def on_slide(e):
    #     speed_text.value = speed_label(e.control.value)
    #     page.update()

    # async def on_slide_end(e):
    #     await send_fan(True, int(e.control.value))

    # slider = ft.Slider(
    #     min=0, max=100, divisions=20, value=0, label="{value}%",
    #     active_color=BRAND, disabled=True, on_change=on_slide, on_change_end=on_slide_end,
    # )

    # def preset(name: str, pct: int) -> ft.Button:
    #     async def on_click(e):
    #         slider.value = pct
    #         speed_text.value = speed_label(pct)
    #         page.update()
    #         await send_fan(True, pct)

    #     return ft.Button(name, expand=True, disabled=True, on_click=on_click)

    # presets = [preset("Off", 0), preset("Low", 35), preset("Medium", 65), preset("High", 100)]

    # def show_mode(manual: bool):
    #     manual_switch.value = manual
    #     slider.disabled = not manual
    #     for b in presets:
    #         b.disabled = not manual
    #     fan_hint.value = hint_for(manual)

    # async def on_mode_change(e):
    #     manual = bool(e.control.value)
    #     show_mode(manual)
    #     page.update()
    #     await send_fan(manual, int(slider.value))

    # manual_switch = ft.Switch(label="Manual", value=False, active_color=BRAND, on_change=on_mode_change)
    # fan_card = card(
    #     ft.Column(
    #         [
    #             ft.Row(
    #                 [ft.Text("Fan control", size=16, weight=ft.FontWeight.W_600, color=INK), manual_switch],
    #                 alignment=ft.MainAxisAlignment.SPACE_BETWEEN,
    #                 vertical_alignment=ft.CrossAxisAlignment.CENTER,
    #             ),
    #             ft.Row(
    #                 [ft.Text("Set speed", size=13, color=MUTED), speed_text],
    #                 alignment=ft.MainAxisAlignment.SPACE_BETWEEN,
    #             ),
    #             slider,
    #             ft.Row(presets, spacing=8),
    #             fan_hint,
    #         ],
    #         spacing=8,
    #     )
    # )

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
    def set_connection(online: bool):
        if online:
            conn_dot.bgcolor, conn_text.value = GOOD, "Connected"
        else:
            conn_dot.bgcolor, conn_text.value = BAD, "Offline, retrying"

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
            hist_low.value, hist_avg.value, hist_high.value = "Collecting readings…", "", ""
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
        for value, d in ((temp_value, temp_detail), (hum_value, hum_detail)):#, (fan_value, fan_detail)): fan speed comment
            value.value, d.value = "--", "Asleep"
        # fan_bar.value = 0 fan_speed comment
        render_history()

    def render(r: Reading):
        # Controls follow the device, unless the user just changed them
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
        # fan_value.value = f"{r.fan_pct} %"  fan speed comment
        # fan_bar.value = r.fan_pct / 100  fan speed comment
        # fan_detail.value = f"{fan_level(r.fan_pct)} · {'manual' if r.manual else 'auto'}"  fan speed comment

        # (fan controls are disabled along with fan_card above, so nothing to sync here)
        # show_mode(r.manual); slider.value = r.fan_pct; speed_text.value = speed_label(r.fan_pct)

        render_history()

    async def poll_loop():
        while True:
            try:
                reading = await device.read()
            except Exception:
                reading = None
            if reading is not None:
                if reading.power and power_switch.value:
                    history.append(reading)
                render(reading)
            set_connection(reading is not None)
            page.update()
            await asyncio.sleep(POLL_SEC)

    # ---- Layout -------------------------------------------------------------
    set_connection(True)
    render_history()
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
                                power_card,
                                hero_card,
                                activity_card,
                                ft.Row([temp_tile, hum_tile], spacing=12),
                                # ft.Row([fan_tile], spacing=12),
#                                fan_card,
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


if __name__ == "__main__":
    ft.run(main)