# -*- coding: utf-8 -*-
# Сценарий монитора Renode, загружается после dma_loss.py.
NACK_START, HOLD_SECOND_CHUNK, RELEASE_NACK = 1, 2, 3
HELD, COUNT, ATTEMPT_NS, ERROR_NS, LENGTH, BYTE = 4, 5, 6, 7, 8, 9
HOLD_BUSY, HOLD_TXIS, RELEASE_FAULT, OUTCOME, START_COUNT = 10, 11, 12, 13, 14
OK, NACK = 0, 1

GPIOC_IDR = 0x48000810
PC13 = 1 << 13
INIT = (0x00, 0xae)
DIM = (0x00, 0x81, 0x2f)
COLUMNS, PAGES = (0x00, 0x21, 0, 127), (0x00, 0x22, 0, 3)
DATA = 0x40
CHUNK = 16
FRAME_BYTES = 128 * 32 // 8
RETRY_NS = 250000000
TIMEOUT_NS = 25000000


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


def mc_run_oled_recovery(screen_addr, screen_size, status_mode, phase_mode, fault):
    machine = monitor.Machine
    bus = machine.SystemBus
    i2c = machine["sysbus.i2c1"]

    def read(command, argument=0):
        return int(i2c.ControlRead(command, argument))

    def writes(first, end):
        result = []
        for index in range(first, end):
            require(read(OUTCOME, index) == OK, "ошибка в успешной записи")
            result.append(tuple(read(BYTE, (index << 8) | offset)
                                for offset in range(read(LENGTH, index))))
        return result

    def screen():
        return sum(int(byte) << (8 * i) for i, byte in enumerate(bus.ReadBytes(screen_addr, screen_size)))

    def complete_half(flag):
        bus.WriteDoubleWord(DMA_INJECT, flag)
        require(bus.ReadDoubleWord(DMA1_ISR) == flag, "DMA не выставил флаг")
        service_dma_irq(bus, flag)

    def press(pressed):
        bus.WriteDoubleWord(GPIOC_IDR, PC13 if pressed else 0)

    def failed_write(index, outcome, stage):
        require(read(COUNT) > index and read(OUTCOME, index) == outcome and read(LENGTH, index) == 0,
                stage + ": ожидался отказ до первого байта")
        return read(ERROR_NS, index)

    def retry_delay(index, stage):
        require(read(COUNT) > index + 1, stage + ": прошивка не возобновила передачу")
        delay = read(ATTEMPT_NS, index + 1) - read(ERROR_NS, index)
        require(delay >= RETRY_NS, "{}: повтор через {:.3f} мс".format(stage, delay / 1e6))
        return delay / 1e6

    def first_frame_after_error(error_ns):
        now = machine.LocalTimeSource.ElapsedVirtualTime.TotalNanoseconds
        until_frame = error_ns + RETRY_NS + 20000000 - now
        require(until_frame > 0, "пропущено окно первого кадра после повтора")
        run_for("{:.9f}".format(until_frame / 1e9))
        return read(COUNT)

    def wait_for_hold(steps, stage):
        for _ in range(steps):
            if read(HELD):
                return
            run_for("0.002")
        require(read(HELD), stage + ": нет ожидания I²C")

    def verify_next_frame(expected, first):
        run_for("0.050")
        require(frame_data(writes(first, read(COUNT)), init=False) == expected,
                "кадр после восстановления отличается от следующего штатного")

    def nack_cases():
        # В Renode 1.17 первый SysTick может досчитать начальное значение
        # 0xffffff до загрузки периода в 1 мс. Это добавляет до 99 мс.
        run_for("0.220")
        require(read(COUNT) == 1, "ожидался один стартовый отказ")
        startup_nack = failed_write(0, NACK, "стартовый NACK")
        require(screen() == status_mode, "при старте ожидался Status")
        end_status = first_frame_after_error(startup_nack)
        startup_ms = retry_delay(0, "стартовый NACK")
        status_frame = frame_data(writes(1, end_status), init=True)

        # SS завершится во время паузы перед повтором. Отложенный NACK
        # теперь должен прийти раньше 25-мс тайм-аута TXIS.
        press(True)
        run_for("0.048")
        press(False)
        run_for("0.064")
        press(True)
        run_for("0.048")
        press(False)
        run_for("0.200")
        end_status = read(COUNT)
        require(screen() == status_mode, "SS распознан до конца межкликового интервала")
        i2c.ControlWrite(HOLD_SECOND_CHUNK, 0)
        wait_for_hold(25, "NACK после 16 байт")
        nack_index = read(COUNT)
        require(writes(end_status, nack_index) == [COLUMNS, PAGES, (DATA,) + status_frame[:CHUNK]],
                "до задержки должно уйти ровно 16 байт текущего кадра")
        complete_half(HT)
        complete_half(TC)
        i2c.ControlWrite(RELEASE_NACK, 0)
        run_for("0.002")
        partial_nack = failed_write(nack_index, NACK, "NACK после 16 байт")
        end_recovery = first_frame_after_error(partial_nack)
        partial_ms = retry_delay(nack_index, "NACK после 16 байт")
        recovered = frame_data(writes(nack_index + 1, end_recovery), init=True)
        require(screen() == phase_mode and recovered != status_frame,
                "после NACK должен прийти новый кадр Phase")
        verify_next_frame(recovered, end_recovery)
        print("LVDT OLED RECOVERY PASS NACK (startup retry {:.3f} ms, retry after 16 bytes {:.3f} ms; "
              "SS -> Phase, HT and TC acknowledged; two {}-byte Phase frames)".format(
                  startup_ms, partial_ms, FRAME_BYTES))

    def timeout_case():
        stage = {HOLD_BUSY: "BUSY", HOLD_TXIS: "TXIS"}[fault]
        run_for("0.060")
        wait_for_hold(70, stage)
        require(screen() == status_mode, "при старте ожидался Status")
        press(True)
        complete_half(HT)
        require(read(HELD), stage + ": HT должен обслуживаться внутри ожидания")
        run_for("0.048")
        press(False)
        run_for("0.200")
        press(True)
        wait_for_hold(25, stage + ", повтор")
        complete_half(TC)
        require(read(HELD), stage + ": TC должен обслуживаться внутри ожидания")
        run_for("0.048")
        press(False)
        run_for("0.390")
        require(screen() == phase_mode, stage + ": SS не выбрал Phase во время отказа")
        attempts = read(COUNT)
        require(attempts >= 2 and not read(HELD), stage + ": нет повторных выходов по тайм-ауту")
        require(read(START_COUNT) == (0 if fault == HOLD_BUSY else attempts),
                stage + ": неожиданное число START во время отказа")
        timeouts = []
        for index in range(attempts):
            error_ns = failed_write(index, fault, stage)
            duration = error_ns - read(ATTEMPT_NS, index)
            # Момент начала отсчитывается с точностью тика SysTick (1 мс).
            require(abs(duration - TIMEOUT_NS) <= 1500000,
                    "{}: тайм-аут через {:.3f} мс".format(stage, duration / 1e6))
            timeouts.append(duration / 1e6)

        i2c.ControlWrite(RELEASE_FAULT, 0)
        end_phase = first_frame_after_error(read(ERROR_NS, attempts - 1))
        retries = [retry_delay(index, stage) for index in range(attempts)]
        recovered = frame_data(writes(attempts, end_phase), init=True)
        verify_next_frame(recovered, end_phase)
        print("LVDT OLED RECOVERY PASS {} ({} timeouts {:.3f}–{:.3f} ms, "
              "minimum retry {:.3f} ms; SS -> Phase, HT and TC acknowledged; "
              "two {}-byte frames)".format(stage, attempts, min(timeouts), max(timeouts),
                                          min(retries), FRAME_BYTES))

    try:
        i2c.ControlWrite(fault, 0)
        boot(bus)
        # Готовое измерение даёт реальные данные для Status и Phase.
        stage_period(bus, (1024, 768))
        for block in range(QUARANTINE + WINDOW):
            complete_half(HT if block % 2 == 0 else TC)
        if fault == NACK_START:
            nack_cases()
        else:
            timeout_case()
    except AssertionError as error:
        print("LVDT OLED RECOVERY FAIL: {}".format(error))
