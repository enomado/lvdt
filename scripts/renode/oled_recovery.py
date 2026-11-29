# -*- coding: utf-8 -*-
# Сценарий монитора Renode, загружается после dma_loss.py.
NACK_START, HOLD_SECOND_CHUNK, RELEASE_NACK = 1, 2, 3
HELD, COUNT, START_NS, NACK_NS, LENGTH, BYTE = 4, 5, 6, 7, 8, 9

GPIOC_IDR = 0x48000810
PC13 = 1 << 13
INIT = (0x00, 0xae)
DIM = (0x00, 0x81, 0x2f)
COLUMNS, PAGES = (0x00, 0x21, 0, 127), (0x00, 0x22, 0, 3)
DATA = 0x40
CHUNK = 16
FRAME_BYTES = 128 * 32 // 8
RETRY_NS = 250000000


def frame_data(writes, init):
    header = writes[:-FRAME_BYTES // CHUNK]
    require(header[-2:] == [COLUMNS, PAGES], "не задана полная область 128×32")
    if init:
        require(header[0] == INIT and DIM in header[:-2], "пропущены init или яркость DIM")
    else:
        require(header == [COLUMNS, PAGES], "повторная инициализация после успешного кадра")
    chunks = writes[len(header):]
    require(all(len(chunk) == CHUNK + 1 and chunk[0] == DATA for chunk in chunks),
            "повреждён фрагмент данных SSD1306")
    data = tuple(byte for chunk in chunks for byte in chunk[1:])
    require(len(data) == FRAME_BYTES and any(data), "ожидался полный непустой кадр OLED")
    return data


def mc_run_oled_recovery(screen_addr, screen_size, status_mode, phase_mode):
    machine = monitor.Machine
    bus = machine.SystemBus
    i2c = machine["sysbus.i2c1"]

    def read(command, argument=0):
        return int(i2c.ControlRead(command, argument))

    def writes(first, end):
        result = []
        for index in range(first, end):
            require(read(NACK_NS, index) == 0, "неожиданный NACK в успешной записи")
            result.append(tuple(read(BYTE, (index << 8) | offset)
                                for offset in range(read(LENGTH, index))))
        return result

    def screen():
        return sum(int(byte) << (8 * i) for i, byte in enumerate(bus.ReadBytes(screen_addr, screen_size)))

    def complete_half(flag):
        bus.WriteDoubleWord(DMA_INJECT, flag)
        require(bus.ReadDoubleWord(DMA1_ISR) == flag, "DMA не выставил флаг")
        service_dma_irq(bus, flag)

    def retry_delay(index, stage):
        require(read(COUNT) > index, stage + ": прошивка не подтвердила NACK")
        nack = read(NACK_NS, index)
        length = read(LENGTH, index)
        require(nack > 0 and length == 0,
                "{}: ожидался NACK адреса (NACK в {} нс, {} байт)".format(stage, nack, length))
        require(read(COUNT) > index + 1, stage + ": прошивка не возобновила передачу")
        delay = read(START_NS, index + 1) - nack
        require(delay >= RETRY_NS, "{}: повтор через {:.3f} мс".format(stage, delay / 1e6))
        return delay / 1e6

    try:
        i2c.ControlWrite(NACK_START, 0)
        boot(bus)
        # До первого кадра есть измерение, чтобы Status и Phase рисовали
        # разные данные вместо общей заглушки SEP WAIT / ACQUIRING.
        stage_period(bus, (1024, 768))
        for block in range(QUARANTINE + WINDOW):
            complete_half(HT if block % 2 == 0 else TC)
        # В Renode 1.17 первый SysTick может досчитать начальное значение
        # 0xffffff до загрузки периода в 1 мс. Это добавляет до 99 мс.
        run_for("0.220")
        count = read(COUNT)
        require(count == 1 and read(NACK_NS, 0) > 0,
                "нет стартового NACK (записей I²C: {})".format(count))
        require(screen() == status_mode, "при старте ожидался Status")
        now = machine.LocalTimeSource.ElapsedVirtualTime.TotalNanoseconds
        until_status = read(NACK_NS, 0) + 270000000 - now
        require(until_status > 0, "пропущено окно первого кадра Status")
        run_for("{:.9f}".format(until_status / 1e9))
        end_status = read(COUNT)
        startup_ms = retry_delay(0, "стартовый NACK")
        status_frame = frame_data(writes(1, end_status), init=True)

        i2c.ControlWrite(HOLD_SECOND_CHUNK, 0)
        run_for("0.040")
        require(read(HELD), "HAL не ждёт ответ I²C после первого фрагмента")
        nack_index = read(COUNT)
        require(writes(end_status, nack_index) == [COLUMNS, PAGES, (DATA,) + status_frame[:CHUNK]],
                "до задержки должно уйти ровно 16 байт текущего кадра")

        bus.WriteDoubleWord(GPIOC_IDR, PC13)
        complete_half(HT)
        run_for("0.048")
        bus.WriteDoubleWord(GPIOC_IDR, 0)
        run_for("0.064")
        bus.WriteDoubleWord(GPIOC_IDR, PC13)
        complete_half(TC)
        run_for("0.048")
        bus.WriteDoubleWord(GPIOC_IDR, 0)
        run_for("0.390")
        require(read(HELD) and read(COUNT) == nack_index, "I²C вышел из ожидания до конца SS и IRQ")
        require(screen() == phase_mode, "SS не выбрал Phase во время ожидания I²C")

        i2c.ControlWrite(RELEASE_NACK, 0)
        run_for("0.270")
        end_phase = read(COUNT)
        partial_ms = retry_delay(nack_index, "NACK после 16 байт")
        phase_frame = frame_data(writes(nack_index + 1, end_phase), init=True)
        require(phase_frame != status_frame, "после SS восстановился прежний экран")
        run_for("0.050")
        require(frame_data(writes(end_phase, read(COUNT)), init=False) == phase_frame,
                "кадр после восстановления отличается от штатного кадра Phase")
        print("LVDT OLED RECOVERY PASS (startup retry {:.3f} ms, retry after 16 bytes {:.3f} ms; "
              "SS -> Phase, HT and TC acknowledged while waiting; two {}-byte Phase frames)".format(
                  startup_ms, partial_ms, FRAME_BYTES))
    except AssertionError as error:
        print("LVDT OLED RECOVERY FAIL: {}".format(error))
