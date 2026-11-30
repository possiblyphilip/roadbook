import json
import os
import subprocess
import sys
from PIL import Image, ImageDraw, ImageFont
from evdev import InputDevice, ecodes
from time import time as now

GPX_DIR = "/home/ben"
GPS_OUTPUT_PATH = "/tmp/eink_gps.bmp"
TMP_GPS_PATH = "/tmp/eink_gps_temp.bmp"
INPUT_EVENT = "/dev/input/event5"

font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 36)
small_font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 24)

pressed_keys = set()
last_button_time = 0
DEBOUNCE_MS = 300


def get_temp_c():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return int(f.read().strip()) / 1000.0
    except Exception:
        return None


def get_ip():
    try:
        result = subprocess.check_output("hostname -I", shell=True).decode().strip()
        return result.split()[0] if result else None
    except Exception:
        return None


def list_gpx_files():
    return sorted([f for f in os.listdir(GPX_DIR) if f.endswith(".gpx")])


def format_elapsed(seconds):
    total = int(max(0, seconds))
    hours = total // 3600
    minutes = (total % 3600) // 60
    secs = total % 60
    return f"{hours:02d}:{minutes:02d}:{secs:02d}"


def get_resume_state_path(filename):
    basename = os.path.splitext(filename)[0]
    return os.path.join(GPX_DIR, ".roadbook_logs", f"{basename}.json")


def load_resume_state(filename):
    state_path = get_resume_state_path(filename)
    if not os.path.exists(state_path):
        return None
    try:
        with open(state_path, "r") as f:
            return json.load(f)
    except Exception:
        return None


def render_menu(files, selected_idx):
    img = Image.new("L", (825, 224), 255)
    draw = ImageDraw.Draw(img)

    window_size = 5
    half = window_size // 2
    start = max(0, selected_idx - half)
    end = min(len(files), start + window_size)
    if end - start < window_size:
        start = max(0, end - window_size)

    for i, name in enumerate(files[start:end]):
        y = i * 40 + 10
        prefix = "> " if start + i == selected_idx else "  "
        draw.text((10, y), prefix + name, font=font, fill=0)

    temp = get_temp_c()
    ip = get_ip()

    text_lines = []
    if ip:
        text_lines.append(ip)
    if temp is not None:
        text_lines.append(f"{temp:.1f}°C")

    y_offset = 224 - 10
    for line in reversed(text_lines):
        bbox = draw.textbbox((0, 0), line, font=font)
        tx = 825 - bbox[2] - 10
        ty = y_offset - bbox[3]
        draw.text((tx, ty), line, font=font, fill=0)
        y_offset = ty - 5

    final = img.rotate(90, expand=True).quantize(colors=16)
    final.save(TMP_GPS_PATH, format="BMP")
    os.replace(TMP_GPS_PATH, GPS_OUTPUT_PATH)


def render_resume_prompt(filename, state, selected_option):
    img = Image.new("L", (825, 224), 255)
    draw = ImageDraw.Draw(img)

    draw.text((10, 10), filename, font=font, fill=0)
    draw.line((10, 52, 815, 52), fill=0, width=1)

    draw.text((10, 62), "Previous run found", font=font, fill=0)

    odo = state.get("total_distance_km", 0.0)
    sp_idx = state.get("special_idx", 0)
    sp_total = state.get("waypoint_count", 0)
    elapsed = format_elapsed(state.get("elapsed_seconds", 0))

    details = [
        f"Odo: {odo:.2f} km",
        f"Wpt: {sp_idx}/{sp_total}",
        f"Time: {elapsed}",
    ]

    y = 108
    for line in details:
        draw.text((20, y), line, font=small_font, fill=0)
        y += 28

    options = ["Resume", "Start over"]
    y = 62
    x_positions = [520, 520]

    for i, option in enumerate(options):
        bbox = draw.textbbox((0, 0), option, font=font)
        box = [x_positions[i] - 10, y - 6, x_positions[i] + bbox[2] + 10, y + bbox[3] + 6]
        if i == selected_option:
            draw.rectangle(box, fill=0)
            draw.text((x_positions[i], y), option, font=font, fill=255)
        else:
            draw.rectangle(box, outline=0)
            draw.text((x_positions[i], y), option, font=font, fill=0)
        y += 58

    footer = "NEXT/PREV choose  VOL+ confirm  VOL- back"
    draw.text((10, 196), footer, font=small_font, fill=0)

    final = img.rotate(90, expand=True).quantize(colors=16)
    final.save(TMP_GPS_PATH, format="BMP")
    os.replace(TMP_GPS_PATH, GPS_OUTPUT_PATH)


def launch_selected_file(filename, start_mode):
    full_path = os.path.join(GPX_DIR, filename)
    subprocess.run(["/usr/bin/python3", "/home/ben/bluetooth_tulip_extractor.py", full_path, start_mode])
    sys.exit(0)


def button_loop(files):
    selected = 0
    mode = "file_select"
    resume_option = 0
    pending_file = None
    pending_state = None
    render_menu(files, selected)

    global last_button_time, pressed_keys

    try:
        dev = InputDevice(INPUT_EVENT)
        print(f"Listening for input from: {dev.name}")
        for event in dev.read_loop():
            if event.type == ecodes.EV_KEY:
                t = now() * 1000

                try:
                    keyname = ecodes.KEY[event.code]
                except Exception:
                    keyname = str(event.code)
                print(f"[EVENT] code={event.code} ({keyname}), value={event.value}, time={int(t)}")

                if event.value == 1 and event.code == 164:
                    print("Special combo button (164) pressed — exiting...")
                    os._exit(0)

                if event.value == 1:
                    pressed_keys.add(event.code)
                elif event.value == 0:
                    pressed_keys.discard(event.code)

                if t - last_button_time < DEBOUNCE_MS:
                    continue
                last_button_time = t

                if event.value != 1:
                    continue

                if mode == "file_select":
                    if event.code == 115:  # VOLUMEUP
                        pending_file = files[selected]
                        pending_state = load_resume_state(pending_file)
                        if pending_state:
                            resume_option = 0
                            mode = "resume_prompt"
                            render_resume_prompt(pending_file, pending_state, resume_option)
                        else:
                            launch_selected_file(pending_file, "--start-over")
                    elif event.code == 165:  # NEXT
                        selected = (selected + 1) % len(files)
                        render_menu(files, selected)
                    elif event.code == 163:  # PREV
                        selected = (selected - 1) % len(files)
                        render_menu(files, selected)

                elif mode == "resume_prompt":
                    if event.code == 165 or event.code == 163:  # NEXT/PREV toggle
                        resume_option = 1 - resume_option
                        render_resume_prompt(pending_file, pending_state, resume_option)
                    elif event.code == 115:  # VOLUMEUP confirm
                        if resume_option == 0:
                            launch_selected_file(pending_file, "--resume")
                        else:
                            launch_selected_file(pending_file, "--start-over")
                    elif event.code == 114:  # VOLUMEDOWN back
                        mode = "file_select"
                        render_menu(files, selected)

    except FileNotFoundError:
        print(f"Device {INPUT_EVENT} not found. Exiting.")
    except Exception as e:
        print(f"Error reading input device: {e}")


def main():
    files = list_gpx_files()
    if files:
        button_loop(files)


if __name__ == "__main__":
    main()
