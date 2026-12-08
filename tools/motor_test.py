"""
СӨЖ №3, 15-нұсқа — 4WD роботтың моторларын компьютерден тексеру (Python)
Ернат Маратұлы, РиРС 23-11

Робот прошивкасы: robot_v15.ino (өзгертудің қажеті жоқ).
Байланыс: Bluetooth (әдепкі) немесе USB кабель.

Орнату (бір рет):
    pip install bleak pyserial

Іске қосу:
    python motor_test.py                 # Bluetooth арқылы, роботты өзі табады
    python motor_test.py --port COM5     # USB кабель арқылы (Windows-та COM нөмірі Device Manager-де)
    python motor_test.py --speed 70      # сынақ жылдамдығы, % (әдепкі 60)

Маңызды: сайттағы Bluetooth байланысын алдымен ажырат — роботқа бір уақытта бір ғана құрылғы қосыла алады.
Роботты көтеріп ұста немесе дөңгелектері еденге тимейтіндей қой.
"""
import argparse
import asyncio
import json
import sys
import time

NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"   # компьютер → робот
NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"   # робот → компьютер


# ---------------------------------------------------------------- байланыс
class Link:
    """Bluetooth немесе USB арқылы JSON жолдарын жіберу/қабылдау."""

    def __init__(self):
        self.tel = None          # соңғы телеметрия
        self.imu = False         # MPU-6050 табылды ма
        self.buf = ""

    def feed(self, text):
        self.buf += text
        while "\n" in self.buf:
            line, self.buf = self.buf.split("\n", 1)
            line = line.strip()
            if line.startswith("@"):
                line = line[1:]
            if line.startswith("{"):
                try:
                    d = json.loads(line)
                    if "map" not in d:
                        self.tel = d
                except json.JSONDecodeError:
                    pass
        if len(self.buf) > 20000:
            self.buf = ""


class BleLink(Link):
    async def open(self):
        from bleak import BleakClient, BleakScanner
        print("Bluetooth: ROBOT-V15 ізделуде (10 с)...")
        dev = await BleakScanner.find_device_by_filter(
            lambda d, ad: (d.name or ad.local_name or "").startswith("ROBOT-V15"), timeout=10)
        if not dev:
            sys.exit("Робот табылмады. Робот қосулы ма? Сайттағы Bluetooth байланысы ажыратылды ма?")
        print(f"Табылды: {dev.name} ({dev.address}), қосылуда...")
        self.cl = BleakClient(dev)
        await self.cl.connect()
        await self.cl.start_notify(NUS_TX, lambda _, data: self.feed(data.decode("utf-8", "ignore")))

    async def send(self, obj):
        await self.cl.write_gatt_char(NUS_RX, json.dumps(obj).encode(), response=True)

    async def close(self):
        try:
            await self.send({"c": "stop"})
            await self.cl.disconnect()
        except Exception:
            pass


class SerialLink(Link):
    def __init__(self, port):
        super().__init__()
        self.port = port

    async def open(self):
        import serial
        print(f"USB: {self.port} ашылуда...")
        self.ser = serial.Serial(self.port, 115200, timeout=0)
        self.ser.dtr = False
        self.ser.rts = False
        print("ESP32 қайта іске қосылуы мүмкін: 3 с күтеміз (гироскоп калибрленеді, роботты қозғалтпа)...")
        await asyncio.sleep(3.0)
        asyncio.create_task(self._reader())

    async def _reader(self):
        while True:
            n = self.ser.in_waiting
            if n:
                self.feed(self.ser.read(n).decode("utf-8", "ignore"))
            await asyncio.sleep(0.02)

    async def send(self, obj):
        self.ser.write((json.dumps(obj) + "\n").encode())

    async def close(self):
        try:
            await self.send({"c": "stop"})
            await asyncio.sleep(0.2)
            self.ser.close()
        except Exception:
            pass


# ---------------------------------------------------------------- көмекшілер
async def ainput(prompt):
    return await asyncio.get_event_loop().run_in_executor(None, input, prompt)

async def wait_tel(link, timeout=6.0):
    t0 = time.time()
    while link.tel is None and time.time() - t0 < timeout:
        if isinstance(link, SerialLink):
            await link.send({"c": "ping"})        # USB-де телеметрия тек командадан кейін басталады
        await asyncio.sleep(0.3)
    if link.tel is None:
        sys.exit("Роботтан дерек келмеді. Прошивка robot_v15.ino жүктелген бе?")


async def drive_for(link, left, right, seconds):
    """Роботтың қауіпсіздік таймері 0,45 с, сондықтан команданы 0,1 с сайын қайталаймыз."""
    t_end = time.time() + seconds
    while time.time() < t_end:
        await link.send({"c": "drive", "l": left, "r": right})
        await asyncio.sleep(0.1)
    await link.send({"c": "stop"})
    await asyncio.sleep(0.6)                      # толық тоқтасын


def snap(link):
    d = link.tel or {}
    return d.get("tl", 0), d.get("tr", 0), d.get("th", 0.0)


async def step(link, name, left, right, seconds, expect):
    """expect: (сол энкодер, оң энкодер, бұрыш) күтілетін бағыты: +1, -1 немесе 0."""
    l0, r0, th0 = snap(link)
    print(f"\n▸ {name}: сол = {left:+d} %, оң = {right:+d} %, {seconds} с")
    await drive_for(link, left, right, seconds)
    l1, r1, th1 = snap(link)
    dl, dr, dth = l1 - l0, r1 - r0, th1 - th0
    print(f"   энкодер: сол {dl:+d} тик, оң {dr:+d} тик | бұрылу Δθ = {dth:+.1f}°")
    notes = []
    if expect[0] and abs(dl) < 3:
        notes.append("СОЛ энкодер санамады (мотор айналмады немесе энкодер/дискі ақаулы)")
    if expect[1] and abs(dr) < 3:
        notes.append("ОҢ энкодер санамады (мотор айналмады немесе энкодер/дискі ақаулы)")
    if not expect[0] and abs(dl) > 6:
        notes.append("сол жақ айналмауы керек еді — сымдар ауысып кеткен болуы мүмкін")
    if not expect[1] and abs(dr) > 6:
        notes.append("оң жақ айналмауы керек еді — сымдар ауысып кеткен болуы мүмкін")
    if expect[2] and not link.imu:
        notes.append("IMU жоқ — бұрылыс бағыты тексерілмеді")
    elif expect[2] and abs(dth) <= 5:
        notes.append(f"гироскоп тек {dth:+.1f}° көрсетті: робот шынымен бұрылмады "
                     "(дөңгелектер тайғанады / қуат аз — --speed 80 көр) немесе гироскоп дұрыс оқылмайды")
    elif expect[2] and (dth > 0) != (expect[2] > 0):
        notes.append("бұрылыс кері: сайттағы «Бағыттарды тексеру» шеберін қайта жаса")
    print("   " + ("НАЗАР: " + "; ".join(notes) if notes else "дұрыс"))
    return {"name": name, "dl": dl, "dr": dr, "dth": dth, "ok": not notes}


async def ramp(link):
    """Жаңа моторлардың қозғала бастайтын ең аз PWM мәнін табу (pwmMin)."""
    print("\n▸ Ең аз PWM-ді табу: екі жақ та 20 %-дан бастап біртіндеп күшейеді")
    found = {"L": None, "R": None}
    for p in range(20, 101, 5):
        l0, r0, _ = snap(link)
        await drive_for(link, p, p, 0.8)
        l1, r1, _ = snap(link)
        if found["L"] is None and abs(l1 - l0) >= 3:
            found["L"] = p
        if found["R"] is None and abs(r1 - r0) >= 3:
            found["R"] = p
        print(f"   {p:3d} %: сол {l1 - l0:+d}, оң {r1 - r0:+d} тик")
        if found["L"] and found["R"]:
            break
    if found["L"] and found["R"]:
        pmin = max(found["L"], found["R"]) + 3
        print(f"   Сол жақ {found['L']} %-да, оң жақ {found['R']} %-да қозғалды. Ұсынылатын pwmMin = {pmin} %")
        return pmin
    print("   Бір жақ 100 %-да да қозғалмады: батарея зарядын, L298N сымдарын және энкодерді тексер.")
    return None


async def manual(link, speed):
    print("\nҚолмен басқару: w — алға, s — артқа, a — солға, d — оңға, q — шығу (әріп + Enter, 1 с жүреді)")
    moves = {"w": (speed, speed), "s": (-speed, -speed), "a": (-speed, speed), "d": (speed, -speed)}
    while True:
        k = (await ainput("> ")).strip().lower()
        if k == "q":
            break
        if k in moves:
            l0, r0, th0 = snap(link)
            await drive_for(link, *moves[k], 1.0)
            l1, r1, th1 = snap(link)
            print(f"   сол {l1 - l0:+d}, оң {r1 - r0:+d} тик, Δθ = {th1 - th0:+.1f}°")


# ---------------------------------------------------------------- негізгі
async def main():
    ap = argparse.ArgumentParser(description="4WD мотор сынағы (robot_v15)")
    ap.add_argument("--port", help="USB порт, мысалы COM5 немесе /dev/ttyUSB0. Берілмесе — Bluetooth")
    ap.add_argument("--speed", type=int, default=60, help="сынақ жылдамдығы, %% (әдепкі 60)")
    ap.add_argument("--no-ramp", action="store_true", help="ең аз PWM іздеуді өткізіп жіберу")
    a = ap.parse_args()
    v = max(20, min(100, a.speed))

    link = SerialLink(a.port) if a.port else BleLink()
    await link.open()
    try:
        await wait_tel(link)
        d = link.tel
        link.imu = bool(d.get('imu'))
        print(f"\nРобот: {d.get('id')} | IMU: {'бар' if d.get('imu') else 'ЖОҚ'} | режим: {d.get('mode')}")
        if d.get("mode") != "MAN":
            await link.send({"c": "stop"})
        await link.send({"c": "set", "k": "guard", "v": 0})      # сынақ кезінде алдыңғы кедергіде тоқтауды өшіреміз
        await ainput("\nРоботты көтеріп ұста (дөңгелектер еркін айналсын), дайын болсаң Enter бас...")

        res = []
        res.append(await step(link, "Тек СОЛ жақ алға", v, 0, 1.5, (+1, 0, 0)))
        res.append(await step(link, "Тек СОЛ жақ артқа", -v, 0, 1.5, (+1, 0, 0)))
        res.append(await step(link, "Тек ОҢ жақ алға", 0, v, 1.5, (0, +1, 0)))
        res.append(await step(link, "Тек ОҢ жақ артқа", 0, -v, 1.5, (0, +1, 0)))
        res.append(await step(link, "Екі жақ алға", v, v, 1.5, (+1, +1, 0)))
        res.append(await step(link, "Екі жақ артқа", -v, -v, 1.5, (+1, +1, 0)))
        await ainput("\nЕнді роботты еденге қой (айналасында 0,5 м бос орын), дайын болсаң Enter бас...")
        res.append(await step(link, "Солға бұрылу (орнында)", -v, v, 1.0, (+1, +1, +1)))
        res.append(await step(link, "Оңға бұрылу (орнында)", v, -v, 1.0, (+1, +1, -1)))

        pmin = None if a.no_ramp else await ramp(link)

        print("\n================ ҚОРЫТЫНДЫ ================")
        for r in res:
            print(f"{'ДҰРЫС ' if r['ok'] else 'НАЗАР '} {r['name']:<26} сол {r['dl']:+5d}  оң {r['dr']:+5d}  Δθ {r['dth']:+6.1f}°")
        fw = [r for r in res if r["name"] == "Екі жақ алға"][0]
        if fw["dl"] and fw["dr"]:
            ratio = abs(fw["dl"]) / max(1, abs(fw["dr"]))
            if ratio < 0.85 or ratio > 1.18:
                print(f"Ескерту: сол/оң жылдамдық айырмашылығы үлкен ({ratio:.2f}). Бір жақ тартпай тұр — моторды/дөңгелекті тексер.")
            else:
                print(f"Сол/оң теңгерімі жақсы ({ratio:.2f}).")
        print("4 моторды көзбен де тексер: әр жақтағы алдыңғы және артқы дөңгелек бір бағытқа айналуы керек.")
        print("Бір жақтағы екі мотор қарама-қарсы айналса — сол мотордың екі сымын L298N клеммасында ауыстыр.")

        if pmin:
            ans = (await ainput(f"\nРоботқа pwmMin = {pmin} % сақтайық па? (y/n): ")).strip().lower()
            if ans == "y":
                await link.send({"c": "set", "k": "pwmMin", "v": pmin})
                await asyncio.sleep(0.5)
                print("Сақталды.")
        if (await ainput("\nҚолмен басқаруды ашайық па? (y/n): ")).strip().lower() == "y":
            await manual(link, v)
    finally:
        try:
            await link.send({"c": "set", "k": "guard", "v": 1})   # қорғанысты қайта қосу
            await asyncio.sleep(0.3)
        except Exception:
            pass
        await link.close()
        print("Байланыс жабылды.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nТоқтатылды.")
