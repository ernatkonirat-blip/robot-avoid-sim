"""
СӨЖ №3, 15-нұсқа — радарды, артқы датчикті және зуммерді компьютерден тексеру (Python)
Ернат Маратұлы, РиРС 23-11

Робот прошивкасы: robot_v15.ino (радары бар жаңа нұсқа).
Бұл файл motor_test.py-мен бір папкада тұруы керек (байланыс бөлігін сол жерден алады).

Орнату (бір рет):
    pip install bleak pyserial

Іске қосу:
    python radar_test.py                 # Bluetooth арқылы
    python radar_test.py --port COM5     # USB кабель арқылы

Сайттағы Bluetooth байланысын алдымен ажырат. Моторлар бұл сынақта айналмайды.
"""
import argparse
import asyncio
import statistics
import sys
import time

from motor_test import BleLink, SerialLink, ainput, wait_tel

RA = [-60, -45, -30, -15, 0, 15, 30, 45, 60]


def fmt(d):
    return "  жоқ " if d is None or d < 0 else f"{d:5.2f} м"


async def yes(q):
    a = (await ainput(q + " (y/n): ")).strip().lower()
    return a in ("y", "yes", "и", "иә", "д", "да")


async def watch(link, title, getter, seconds=6.0):
    """Қашықтықты тірідей көрсетеді, соңында медианасын қайтарады."""
    print(f"   {title}: {seconds:.0f} с бойы өлшеймін")
    vals, t0 = [], time.time()
    while time.time() - t0 < seconds:
        await asyncio.sleep(0.25)
        d = getter(link.tel)
        if d is not None and d > 0:
            vals.append(d)
        print(f"\r   қазір: {fmt(d)}   ", end="", flush=True)
    print()
    m = statistics.median(vals) if vals else None
    print(f"   медиана: {fmt(m).strip()}, ең жақыны: {fmt(min(vals)).strip() if vals else 'жоқ'}, өлшеу саны: {len(vals)}")
    return m


async def hold(link, a):
    await link.send({"c": "srv", "a": a})
    await asyncio.sleep(0.6)


async def main():
    ap = argparse.ArgumentParser(description="Радар, артқы датчик және зуммер сынағы (robot_v15)")
    ap.add_argument("--port", help="USB порт, мысалы COM5. Берілмесе — Bluetooth")
    a = ap.parse_args()

    link = SerialLink(a.port) if a.port else BleLink()
    await link.open()
    res = []
    try:
        await wait_tel(link)
        d = link.tel
        print(f"\nРобот: {d.get('id')} | режим: {d.get('mode')}")
        if "rb" not in d:
            sys.exit("Роботта ескі прошивка тұр (радар жоқ). Жаңа robot_v15.ino-ны жүктеп, қайта іске қос.")
        await link.send({"c": "stop"})
        await link.send({"c": "set", "k": "radar", "v": 1})
        await asyncio.sleep(0.5)

        # 1. Зуммер
        print("\n▸ 1. Зуммер: 3 рет дыбыс береді")
        await link.send({"c": "beep", "n": 3})
        await asyncio.sleep(1.0)
        ok = await yes("   3 рет «пип» естідің бе?")
        res.append(("Зуммер", ok, "" if ok else "19-пин, 100 Ом және «+/−» аяқтарын тексер"))

        # 2. Серво бағыты
        print("\n▸ 2. Радар сервосы")
        await hold(link, 0)
        ok0 = await yes("   Радар қазір тура АЛҒА қарап тұр ма?")
        if not ok0:
            print("   Центрді түзетейік. Оң сан — солға, теріс сан — оңға бұрады (°).")
            c = 0
            while True:
                s = (await ainput(f"   Түзету мәнін жаз (қазір {c}°), дұрыс болса Enter: ")).strip()
                if not s:
                    break
                try:
                    c = max(-40, min(40, int(s)))
                except ValueError:
                    continue
                await link.send({"c": "set", "k": "srvC", "v": c})
                await asyncio.sleep(0.3)
                await hold(link, 0)
            ok0 = True
            res.append(("Радар центрі", True, f"түзету {c}° роботқа сақталды"))
        else:
            res.append(("Радар центрі", True, ""))
        await hold(link, 60)
        left = await yes("   Радар енді СОЛҒА (роботтың сол жағына) бұрылды ма?")
        if not left:
            await link.send({"c": "set", "k": "srvRev", "v": 1})
            await asyncio.sleep(0.3)
            await hold(link, 60)
            left = await yes("   Кері бағытты қостым. Енді солға бұрылды ма?")
            res.append(("Серво бағыты", left, "srvRev = 1 сақталды" if left else "серво сымын/бекітілуін тексер"))
        else:
            res.append(("Серво бағыты", True, ""))
        await hold(link, -60)
        await asyncio.sleep(0.3)
        await hold(link, 0)

        # 3. Радар датчигі
        print("\n▸ 3. Радар датчигі (алдыңғы HC-SR04)")
        await ainput("   Роботтың АЛДЫНА 20–30 см қашықтыққа қолыңды не кітап қой, сосын Enter бас...")
        m = await watch(link, "Радар 0°", lambda t: t["rb"][4])
        ok = m is not None and 0.1 < m < 0.5
        res.append(("Радар датчигі", ok, f"медиана {fmt(m).strip()}" + ("" if ok else " — TRIG 18, ECHO 35, бөлгіш және 5 В қорегін тексер")))

        # 4. Артқы датчик
        print("\n▸ 4. Артқы датчик")
        await ainput("   Енді роботтың АРТЫНА 20–30 см қашықтыққа қолыңды қой, сосын Enter бас...")
        m = await watch(link, "Артқы 180°", lambda t: t.get("rr"))
        ok = m is not None and 0.1 < m < 0.5
        res.append(("Артқы датчик", ok, f"медиана {fmt(m).strip()}" + ("" if ok else " — TRIG 18, ECHO 36 (VP) сымдарын тексер")))

        # 5. Бүйір датчиктер
        print("\n▸ 5. Бүйір датчиктер")
        await ainput("   Роботтың СОЛ жағына 20–30 см қашықтыққа қолыңды қой, сосын Enter бас...")
        m = await watch(link, "Сол +90°", lambda t: t["s"][4], 4)
        ok = m is not None and 0.1 < m < 0.5
        res.append(("Сол датчик", ok, f"медиана {fmt(m).strip()}" + ("" if ok else " — TRIG 23, ECHO 13")))
        await ainput("   Енді ОҢ жағына қолыңды қой, сосын Enter бас...")
        m = await watch(link, "Оң −90°", lambda t: t["s"][0], 4)
        ok = m is not None and 0.1 < m < 0.5
        res.append(("Оң датчик", ok, f"медиана {fmt(m).strip()}" + ("" if ok else " — TRIG 16, ECHO 34")))

        # 6. Сканер
        print("\n▸ 6. Радар сканері: 4 с бойы −60°…+60° аралығын сканерлейді (қолыңды ал)")
        await link.send({"c": "srv"})
        await asyncio.sleep(4.0)
        rb = link.tel["rb"]
        print("   бұрыш:  " + " ".join(f"{x:+5d}°" for x in RA))
        print("   қашық.: " + " ".join(f"{x:5.2f}" if x > 0 else "  жоқ" for x in rb))
        seen = sum(1 for x in rb if x > 0)
        res.append(("Радар сканері", seen >= 3, f"{seen}/9 бағыт өлшенді" + ("" if seen >= 3 else " — серво бұрылмай тұр ма?")))

    except Exception as e:
        print(f"\nБАЙЛАНЫС ҮЗІЛДІ: {e}")
        print("Робот қайта іске қосылған болуы мүмкін (сол сәтте бір рет «пип» естілді ме?).")
        print("Көбіне себебі — серво ток тартып, ESP32-нің кернеуі түсіп кетеді. Серво қорегін LM2596 5 В-тан ал, аккумуляторларды қос.")
    finally:
        print("\n================ ҚОРЫТЫНДЫ ================")
        for name, ok, note in res:
            print(f"{'ДҰРЫС ' if ok else 'НАЗАР '} {name:<16} {note}")
        try:
            await link.send({"c": "srv"})          # радар сканерге қайтады
        except Exception:
            pass
        await link.close()
        print("Байланыс жабылды.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nТоқтатылды.")
