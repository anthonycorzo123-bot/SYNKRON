import queue
import time

import serial
import serial.tools.list_ports
from PyQt6.QtCore import QThread, pyqtSignal

from simulador import EspVirtual, TS

NOMBRE_SIM = "Simulador"


def puertos():
    return [p.device for p in serial.tools.list_ports.comports()] + [NOMBRE_SIM]


class Enlace(QThread):
    linea = pyqtSignal(str)
    caido = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.vivo = True

    def enviar(self, cmd):
        raise NotImplementedError

    def detener(self):
        self.vivo = False
        self.wait(1500)


class EnlaceSerial(Enlace):
    def __init__(self, puerto, baudios):
        super().__init__()
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = puerto, baudios, 0.1
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()

    def enviar(self, cmd):
        try:
            self.ser.write((cmd + "\n").encode("ascii", "ignore"))
        except serial.SerialException as e:
            self.caido.emit(str(e))

    def run(self):
        buf = b""
        while self.vivo:
            try:
                buf += self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException as e:
                self.caido.emit(str(e))
                break
            *lineas, buf = buf.split(b"\n")
            for l in lineas:
                self.linea.emit(l.decode("ascii", "ignore").strip())
        try:
            self.ser.close()
        except serial.SerialException:
            pass

    def detener(self):
        self.enviar("x")
        time.sleep(0.05)
        super().detener()


class EnlaceSimulador(Enlace):
    def __init__(self):
        super().__init__()
        self.cola = queue.Queue()
        self.paro = False
        self.esp = EspVirtual(self.linea.emit)

    def enviar(self, cmd):
        self.cola.put(cmd)

    def fijar_paro(self, presionado):
        self.paro = presionado

    def run(self):
        t0, k = time.perf_counter(), 0
        while self.vivo:
            k += 1
            espera = t0 + k * TS - time.perf_counter()
            if espera > 0:
                time.sleep(espera)
            elif espera < -0.25:
                t0, k = time.perf_counter(), 0
            self.esp.fijar_paro(self.paro)
            cmds = []
            while not self.cola.empty():
                cmds.append(self.cola.get_nowait())
            self.esp.paso(cmds)
