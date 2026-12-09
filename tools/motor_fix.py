"""
СӨЖ №3, 15-нұсқа — моторлардың бағытын автоматты түзету (Python)
Ернат Маратұлы, РиРС 23-11

Не істейді: әр жақтың моторын жеке айналдырып, сенен «қай жақ айналды, алға ма, артқа ма» деп сұрайды.
Жауап бойынша роботтың жадына swapLR / invL / invR баптауларын өзі жазады. Сымдарды ауыстырудың қажеті жоқ.

Бұл файл motor_test.py-мен бір папкада тұруы керек.

Іске қосу:
    python motor_fix.py                 # Bluetooth арқылы
    python motor_fix.py --port COM9     # USB кабель арқылы

Сайттағы Bluetooth байланысын алдымен ажырат.
"""
import argparse
import asyncio
import sys

from motor_test import BleLink, SerialLink, ainput, wait_tel, drive_for


async def ask(q, opts):
    """opts: {"с": "сол", "о": "оң", ...} — жауап бірінші әрпі бойынша."""
    keys = "/".join(f"{k} — {v}" for k, v in opts.items())
    while True:
        a = (await ainput(f"   {q} ({keys}): ")).strip().lower()
        if a[:1] in opts:
            return a[:1]
        print("   Түсінбедім, қайта жаз.")


async def setk(link, k, v):
    await link.send({"c": "set", "k": k, "v": v})
    await asyncio.sleep(0.6)


async def spin(link, l, r, sec=1.5):
    await ainput("   Дайын болсаң Enter бас — дөңгелектер айналады...")
    await drive_for(link, l, r, sec)


async def main():
    ap = argparse.ArgumentParser(description="Моторлардың бағытын түзету (robot_v15)")
    ap.add_argument("--port", help="USB порт, мысалы COM9. Берілмесе — Bluetooth")
    ap.add_argument("--speed", type=int, default=70, help="сынақ жылдамдығы, %% (әдепкі 70)")
    a = ap.parse_args()
    v = max(30, min(100, a.speed))

    link = SerialLink(a.port) if a.port else BleLink()
    await link.open()
    try:
        await wait_tel(link)
        d = link.tel
        print(f"\nРобот: {d.get('id')} | режим: {d.get('mode')}")
        guard0 = (d.get("cfg") or {}).get("guard", 1)
        await link.send({"c": "stop"})
        await setk(link, "guard", 0)                       # сынақ кезінде алдыңғы кедергіде тоқтауды өшіреміз
        for k in ("swapLR", "invL", "invR"):               # бәрін әдепкіге қайтарамыз
            await setk(link, k, 0)
        await ainput("\nРоботты көтеріп ұста немесе қорапқа қой (дөңгелектер еденге тимесін), сосын Enter бас...")

        # 1. Қай жақ қозғалады?
        print("\n▸ 1. Енді бір ғана жақ айналады. Қай жақ екенін байқа.")
        await spin(link, v, 0)
        side = await ask("Қай жақтағы дөңгелектер айналды?", {"с": "сол", "о": "оң"})
        if side == "о":
            await setk(link, "swapLR", 1)
            print("   Сол мен оң ауыстырылды (swapLR = 1).")

        # 2. Сол жақтың бағыты
        print("\n▸ 2. СОЛ жақ айналады. Алға ма, артқа ма — байқа.")
        await spin(link, v, 0)
        dl = await ask("Сол жақ дөңгелектер қалай айналды?", {"а": "алға", "т": "артқа", "е": "екеуі әртүрлі"})
        if dl == "е":
            print("   НАЗАР: сол жақтағы екі мотор қарама-қарсы айналады. Сол жақтың БІР моторының екі сымын L298N OUT1/OUT2 клеммасында ауыстыр, сосын скриптті қайта іске қос.")
        if dl == "т":
            await setk(link, "invL", 1)
            print("   Сол жақ кері айналдырылды (invL = 1).")

        # 3. Оң жақтың бағыты
        print("\n▸ 3. ОҢ жақ айналады. Алға ма, артқа ма — байқа.")
        await spin(link, 0, v)
        dr = await ask("Оң жақ дөңгелектер қалай айналды?", {"а": "алға", "т": "артқа", "е": "екеуі әртүрлі"})
        if dr == "е":
            print("   НАЗАР: оң жақтағы екі мотор қарама-қарсы айналады. Оң жақтың БІР моторының екі сымын L298N OUT3/OUT4 клеммасында ауыстыр, сосын скриптті қайта іске қос.")
        if dr == "т":
            await setk(link, "invR", 1)
            print("   Оң жақ кері айналдырылды (invR = 1).")

        # 4. Еденде тексеру
        await ainput("\n▸ 4. Енді роботты еденге қой (алдында 1 м бос орын), сосын Enter бас...")
        print("   Алға жүреді (1 с)")
        await spin(link, v, v, 1.0)
        f = await ask("Робот түзу АЛҒА жүрді ме?", {"и": "иә", "ж": "жоқ"})
        print("   Солға бұрылады (орнында, 1 с)")
        await spin(link, -v, v, 1.0)
        l = await ask("Робот СОЛҒА бұрылды ма?", {"и": "иә", "ж": "жоқ"})
        print("   Оңға бұрылады (орнында, 1 с)")
        await spin(link, v, -v, 1.0)
        r = await ask("Робот ОҢҒА бұрылды ма?", {"и": "иә", "ж": "жоқ"})

        print("\n================ ҚОРЫТЫНДЫ ================")
        c = link.tel.get("cfg") or {}
        print(f"swapLR = {c.get('swapLR')}, invL = {c.get('invL')}, invR = {c.get('invR')} — роботтың жадына сақталды.")
        if f == "и" and l == "и" and r == "и":
            print("ДҰРЫС: робот алға, солға және оңға дұрыс жүреді.")
        else:
            print("НАЗАР: бір қозғалыс әлі дұрыс емес. Скриптті қайта іске қосып, сұрақтарға мұқият жауап бер.")
            print("Робот бұрылмай, дөңгелектер ызыңдап тұрса — жылдамдықты көтер: python motor_fix.py --speed 90")
    except Exception as e:
        print(f"\nБАЙЛАНЫС ҮЗІЛДІ: {e}")
    finally:
        try:
            await link.send({"c": "stop"})
            await setk(link, "guard", guard0)              # алдыңғы кедергіде тоқтауды қайтарамыз
        except Exception:
            pass
        await link.close()
        print("Байланыс жабылды.")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nТоқтатылды.")
