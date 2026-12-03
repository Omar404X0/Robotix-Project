from machine import Pin, ADC, PWM
import time

# ================= الإعدادات (عدّلها بعد المعايرة) =================
LOW_LIGHT          = 1500   # أقل منها = ضوء قليل -> افتح الستارة
HIGH_LIGHT         = 2800   # أكتر منها = ضوء عالي -> اقفل الستارة

CURTAIN_OPEN       = 0      # زاوية الستارة مفتوحة
CURTAIN_CLOSED     = 90     # زاوية الستارة مقفولة

SAMPLES            = 10     # عدد القراءات للمتوسط (لتقليل التشويش)
UPDATE_INTERVAL_MS = 200    # زمن التحديث بالمللي ثانية
INVERT_LDR         = False  # False لتوصيلة الـ Voltage Divider الحقيقية
DEBUG_MODE         = True   # خليها False وقت الدمج مع التيم لتقليل الطباعة


# ================= تعريف الـ Pins =================
ldr = ADC(Pin(34))
ldr.atten(ADC.ATTN_11DB)    # يقرأ مدى الجهد الكامل حتى 3.3V

servo = PWM(Pin(18), freq=50)

# ================= متغيرات الحالة =================
curtain_closed = False
last_update    = 0


# ================= الدوال =================
def set_servo_angle(angle):
    """تحريك السيرفو لزاوية آمنة بين 0 و 180 درجة"""
    angle = max(0, min(90, angle))
    pulse_ms = 0.5 + (angle / 90) * 2.0
    servo.duty_u16(int(pulse_ms / 20 * 65535))


def read_light():
    """قراءة متوسط شدة الضوء لتقليل الـ Noise"""
    total = 0
    for _ in range(SAMPLES):
        total += ldr.read()
        time.sleep_us(500)
    value = total // SAMPLES
    return 4095 - value if INVERT_LDR else value


def init_light_system():
    """تُستدعى مرة واحدة في بداية التشغيل"""
    global curtain_closed
    curtain_closed = False
    set_servo_angle(CURTAIN_OPEN)
    print("Light & Curtain System Initialized -> OPEN")


def update_light_system():
    """تُستدعى جوه الـ while True بدون ما تعطّل باقي التيم"""
    global curtain_closed, last_update

    now = time.ticks_ms()
    if time.ticks_diff(now, last_update) < UPDATE_INTERVAL_MS:
        return
    last_update = now

    light = read_light()
    state_changed = False

    if light > HIGH_LIGHT and not curtain_closed:
        # ضوء عالي والستارة مفتوحة -> اقفلها
        set_servo_angle(CURTAIN_CLOSED)
        curtain_closed = True
        state_changed = True

    elif light < LOW_LIGHT and curtain_closed:
        # ضوء قليل والستارة مقفولة -> افتحها
        set_servo_angle(CURTAIN_OPEN)
        curtain_closed = False
        state_changed = True

    if DEBUG_MODE or state_changed:
        print("LIGHT =", light,
              "| Curtain =", "CLOSED" if curtain_closed else "OPEN")


# ================= التشغيل الرئيسي =================
init_light_system()

while True:
    update_light_system()
    # هنا باقي التيم هيستدعي دواله