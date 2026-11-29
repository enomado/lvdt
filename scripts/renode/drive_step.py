# -*- coding: utf-8 -*-
# Сценарий монитора Renode, загружается после dma_loss.py.
from System import Math, MidpointRounding


def run_drive_step(layout, periods_path, change_block, fresh_frame):
    tag_addr, tag_size, sequence_addr, _, _, frame_addr, frame_size, pga_a, pga_b = layout
    bus = monitor.Machine.SystemBus
    read, write = bus.ReadDoubleWord, bus.WriteDoubleWord
    ring = boot(bus)
    empty = tuple(bus.ReadBytes(tag_addr, tag_size))
    mixed_frame = QUARANTINE + WINDOW
    with open(periods_path) as source:
        samples = [tuple(map(float, line.split(","))) for line in source]
    require(len(samples) >= 2 * BLOCK_LEN and len(samples) % BLOCK_LEN == 0,
            "ожидались полные периоды модели до и после ступени")
    periods = [samples[k:k + BLOCK_LEN] for k in range(0, len(samples), BLOCK_LEN)]

    def csrs():
        return tuple(read(address) for address in OPAMP_CSR)

    def csr_writes():
        return tuple(read(address) for address in OPAMP_CSR_WRITES)

    initial = csrs()
    routes = tuple(csr & ~PGA_MASK for csr in initial)
    require(pga_gains(initial) == (2, 2) and csr_writes() == (1, 1)
            and all(csr & OPAMP_ROUTE_MASK == OPAMP_ADC_PGA for csr in initial)
            and tuple(bus.ReadByte(addr) for addr in (pga_a, pga_b)) == (0, 0),
            "после запуска ожидались CSR и программные ступени x2")
    # Совпасть с начальным условием хостового теста до первого IRQ.
    for csr, route, cached_gain in zip(OPAMP_CSR, routes, (pga_a, pga_b)):
        write(csr, route | (1 << PGA_SHIFT))
        bus.WriteByte(cached_gain, 1)
    baseline = csr_writes()
    require(baseline == (2, 2), "ожидалась одна запись настройки стенда на канал")

    def adc_code(voltage, gain):
        delta = int(Math.Round(voltage * gain * 4096.0 / 3.3, MidpointRounding.AwayFromZero))
        return max(0, min(4095, 2048 + delta))

    def hex_dump(address, size):
        return BitConverter.ToString(bus.ReadBytes(address, size)).replace("-", "")

    latest = 0
    last_writes = baseline
    for block in range(1, fresh_frame + 1):
        period = periods[min(max(0, block - change_block + 1), len(periods) - 1)]
        a, b = pga_gains(csrs())
        for k, (voltage_a, voltage_b) in enumerate(period):
            word = adc_code(voltage_a, a) | (adc_code(voltage_b, b) << 16)
            write(DMA_INPUT + 4 * k, word)

        flag = HT if block % 2 else TC
        write(DMA_INJECT, flag)
        require(read(DMA_IRQ_LINE) == 1 and read(DMA1_ISR) == flag,
                "блок #{} не поднял IRQ12 по HT/TC".format(block))
        half = ring if flag == HT else ring + 4 * BLOCK_LEN
        print("LVDT DRIVE STEP ADC BLOCK {} {} {} {}".format(
            block, a, b, hex_dump(half, 4 * BLOCK_LEN)))
        service_dma_irq(bus, flag)
        require(read(DMA_IRQ_LINE) == 0, "IRQ12 остался поднят после W1C")

        writes = csr_writes()
        require(tuple(csr & ~PGA_MASK for csr in csrs()) == routes,
                "изменились поля CSR вне PGA_GAIN")
        if block in (mixed_frame, fresh_frame):
            latest = block
        else:
            require(writes == last_writes, "запись CSR между кадрами, блок #{}".format(block))
        last_writes = writes
        present = tuple(bus.ReadBytes(tag_addr, tag_size)) != empty
        require(present == bool(latest) and (not present or read(sequence_addr) == latest),
                "после блока #{} ожидался latest {}".format(block, latest or "None"))
        if latest == block:
            writes_a, writes_b = (after - before for after, before in zip(writes, baseline))
            print("LVDT DRIVE STEP FRAME {} {} {} {}".format(
                block, writes_a, writes_b, hex_dump(frame_addr, frame_size)))

    print("LVDT DRIVE STEP PASS (ступень #{}, кадры #{} и #{})".format(
        change_block, mixed_frame, fresh_frame))


def mc_run_drive_step(layout, periods_path, change_block, fresh_frame):
    try:
        run_drive_step(map(int, layout.split()), periods_path, change_block, fresh_frame)
    except AssertionError as error:
        print("LVDT DRIVE STEP FAIL: {}".format(error))
