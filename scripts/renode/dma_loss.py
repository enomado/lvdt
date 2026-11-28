# -*- coding: utf-8 -*-
# Сценарий выполняется в Python монитора Renode.
from math import pi, sin

from System import BitConverter

DMA1_ISR = 0x40020000
DMA1_IFCR = DMA1_ISR + 0x04
DMA1_CCR2 = DMA1_ISR + 0x1c
DMA1_CNDTR2 = DMA1_CCR2 + 4
DMA1_CMAR2 = DMA1_CCR2 + 12
DMA_INJECT = DMA1_ISR + 0x100
LATE_TC = 1 << 8
TC, HT = 0x20, 0x40
IRQ = 16 + 12  # Номер исключения Cortex-M для DMA1_CH2.

BLOCK_LEN = 128
WINDOW = 64
QUARANTINE = 2
PARTIAL = WINDOW - 2  # Следующее событие после частичного окна — HT.


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def run_dma_loss(tag_addr, tag_size, sequence_addr, i_addr):
    machine = monitor.Machine
    bus = machine.SystemBus
    nvic = machine["sysbus.nvic"]

    def run_for(seconds):
        monitor.Parse('emulation RunFor "' + seconds + '"')

    # Сброс PWR: Range1 без boost. Остальные регистры PWR хранятся в памяти.
    bus.WriteDoubleWord(0x40007000, 0x0200)  # CR1.VOS = Range1
    bus.WriteDoubleWord(0x40007080, 0x0100)  # CR5.R1MODE = normal
    run_for("0.002")
    require((bus.ReadDoubleWord(DMA1_CCR2) & 0xf) == 0xf, "DMA1_CH2 не взведён")
    require(bus.ReadDoubleWord(DMA1_CNDTR2) == 2 * BLOCK_LEN, "неверный размер кольца DMA")
    ring = bus.ReadDoubleWord(DMA1_CMAR2)
    require(0x20000000 <= ring <= 0x20020000 - 8 * BLOCK_LEN, "CMAR2 вне SRAM")

    # Начальное latest=None даёт значение дискриминанта из этого ELF.
    def tag():
        return tuple(bus.ReadBytes(tag_addr, tag_size))

    empty = tag()

    def no_frame(stage):
        require(tag() == empty, stage + ": доступен старый или преждевременный кадр")

    def frame(sequence, expected_i):
        require(tag() != empty, "нет кадра #{}".format(sequence))
        actual_sequence = bus.ReadDoubleWord(sequence_addr)
        require(actual_sequence == sequence,
                "номер кадра {}, ожидался {}".format(actual_sequence, sequence))
        actual_i = BitConverter.ToInt32(bus.ReadBytes(i_addr, 4), 0)
        require(actual_i == expected_i,
                "I канала A {}, ожидалось {} для кадра #{}".format(actual_i, expected_i, sequence))

    def fill_ring(amplitude):
        sine = [sin(2 * pi * k / BLOCK_LEN) for k in range(BLOCK_LEN)]
        samples = [int(round(amplitude * value)) for value in sine]
        for k, delta in enumerate(samples * 2):
            adc = 2048 + delta
            bus.WriteDoubleWord(ring + 4 * k, adc | (adc << 16))
        return sum(delta * int(round(2047 * value)) for delta, value in zip(samples, sine))

    def irq(ack, pending=0):
        nvic.SetPendingIRQ(IRQ)
        run_for("0.0004")
        # Чтение IFCR в стенде возвращает маску последней записи W1C.
        actual_ack = bus.ReadDoubleWord(DMA1_IFCR)
        actual_pending = bus.ReadDoubleWord(DMA1_ISR)
        require((actual_ack, actual_pending) == (ack, pending),
                "IFCR/ISR = {:#x}/{:#x}, ожидалось {:#x}/{:#x}".format(
                    actual_ack, actual_pending, ack, pending))

    def complete_half(flag):
        bus.WriteDoubleWord(DMA1_CNDTR2, BLOCK_LEN if flag == HT else 2 * BLOCK_LEN)
        bus.WriteDoubleWord(DMA_INJECT, flag)
        irq(flag)

    old_i = fill_ring(1024)
    first = QUARANTINE + WINDOW
    before_loss = first + PARTIAL
    for sequence in range(1, before_loss + 1):
        complete_half(HT if sequence % 2 else TC)
        if sequence < first:
            no_frame("первое окно, блок {}".format(sequence))
        else:
            frame(first, old_i)

    bus.WriteDoubleWord(DMA1_CNDTR2, BLOCK_LEN)
    bus.WriteDoubleWord(DMA_INJECT, HT | LATE_TC)
    irq(HT, pending=TC)
    no_frame("поздний TC")

    # TC сохранился после W1C и обслуживается отдельным IRQ. Оба карантинных
    # блока несут старый сигнал, чтобы заметить их попадание в новое окно.
    irq(TC)
    no_frame("первый карантинный блок")
    complete_half(HT)
    no_frame("второй карантинный блок")

    new_i = fill_ring(-1024)
    for k in range(1, WINDOW + 1):
        complete_half(TC if k % 2 else HT)
        if k < WINDOW:
            no_frame("новое окно, блок {}".format(k))
    recovered = before_loss + QUARANTINE + WINDOW
    frame(recovered, new_i)
    print("LVDT DMA LOSS PASS ({} -> {}, TC preserved, {} + {} blocks)".format(
        first, recovered, QUARANTINE, WINDOW))


def mc_run_dma_loss(tag, width, sequence, i):
    try:
        run_dma_loss(tag, width, sequence, i)
    except AssertionError as error:
        print("LVDT DMA LOSS FAIL: {}".format(error))
