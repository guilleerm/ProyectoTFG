# -*- coding: utf-8 -*-
"""Filtro del monitor de PlatformIO para el banco del robot VEGA (fase 14; fase 15: teclas H, U, T;
fase 16: posicion x, teclas X K J B S R E y la linea EQ POS; fase 17: ensayo de arranque Z / M con
las lineas ARR, compensacion O / 8 / 9 y estimador W, que salen en la linea viva y en el fin de tirada;
fase 18: rumbo mandado, teclas 0 3 4 5 6 C V . , I, las lineas EQ giro / EQ GIRO k / SOSTENIDO, la serie
GIRO de Z / M y la prueba u con el cambio de yaw; fase 19: la altura, teclas < > = * / 7 y e en
equilibrio, las lineas ALT rampa / llega / PARADA, EQ ALT tabla, EQ e POSTURA, PEND y EQ ALT k / QUIETO).

POR QUE EXISTE: la consola del programa imprime cuatro lineas de informe por
segundo (A, B, I, M) y, en equilibrio, diez lineas EQ por segundo. Todo eso hace
falta para el analisis (se guarda entero en logs/ con el filtro log2file), pero
en la pantalla del banco no deja ver lo que importa: si una tecla se ha
aceptado o rechazado, en que estado esta el robot y que hay que pulsar despues.

QUE HACE: NO toca el programa de la placa ni el fichero de log. En
platformio.ini va DESPUES de log2file, y PlatformIO aplica los filtros de
recepcion en el orden de la lista: log2file guarda el texto completo y este
filtro solo decide que se ve en la pantalla:
  - los avisos que deciden algo (ARMADO, patas, LAZO, EQ e / r / ENTRA / FIN,
    ganancias, CORTE, RECHAZADO, MARCA, errores y panicos), traducidos a una
    linea corta;
  - en equilibrio, dos lineas por segundo con la inclinacion y una barra;
  - fuera del equilibrio, una linea de ESTADO con la tecla siguiente, solo
    cuando cambia o cada 10 s;
  - al acabar cada tirada, una lectura automatica (LENTO / VAIVEN / ZUMBA /
    BIEN) con los criterios de 26_DISENO_EQUILIBRIO.md par. 4, y que tecla toca.
Para ver la consola completa como antes:
  ~/.platformio/penv/bin/pio device monitor -f default -f esp32_exception_decoder -f log2file
"""

import re
import time

from platformio.device.monitor.filters.base import DeviceMonitorFilterBase

ANSI = re.compile(r"\x1b\[[0-9;]*m")

# Escaleras del programa (src/main.cpp, EQ_KP / EQ_KD): solo para los consejos
KD_OBJETIVO_INICIAL = 1.2   # 26 par. 4: subir Kd hasta 1,2 antes de juzgar la oscilacion


def _f(m, i, defecto=0.0):
    try:
        return float(m.group(i))
    except (TypeError, ValueError, IndexError):
        return defecto


class VegaBanco(DeviceMonitorFilterBase):
    NAME = "vega"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._buf = ""
        self._reiniciar()

    def _reiniciar(self):
        """Estado que se pierde al reiniciar la placa."""
        self.estado = "?"
        self.patas = False
        self.th0 = None
        self.eq = False
        self.kp = 27.0             # los de arranque del programa (DECIDIDO 27/10/2026)
        self.kd = 3.0
        self.kv = 0.30
        self.bat = None
        self.n_eq = 0
        self.ult_estado_txt = ""
        self.ult_estado_t = 0.0
        # (fase 15) tasa de la IMU, pulso T y cuenta de pulsos validos por configuracion
        self.imu_hz = 100          # la aplicada (la de arranque del programa)
        self.imu_real = None       # Hz reales del vector de rotacion (linea B)
        self.giro_real = None      # Hz reales del giroscopo (linea I)
        self.lat_max = None        # lat max de la ultima ventana de 1 s (us)
        self.bno_lat = None        # (min, max) de la fusion interna (us)
        self.pulso_v = 0.5
        self.pulsos = {}           # (imu Hz, Kd, amplitud) -> [validos, cumplen]
        # (fase 16) termino de posicion y cuenta de escalones por Kx
        self.pos_on = False
        self.kx = 0.40             # (fase 18) el de arranque del programa: DECIDIDO 28/10/2026 (era 0,02)
        self.signo = 1
        self.escalones = {}        # ("E", Kx) -> [validos, cumplen]
        # (fase 17) ensayo de arranque y configuracion de la compensacion / estimador
        self.arr_obj = "FOC1"      # el de arranque del programa (tecla Z)
        self.arr_series = {}       # objetivo -> series completas
        self.comp = "on"           # (fase 18) arranca ENCENDIDA a 0,30 V (DECIDIDO 28/10/2026)
        self.uf = 0.30
        self.vel = "lib"
        # (fase 18) rumbo: ganancias, fuente y cuenta de escalones por (Kpsi, Kr, |escalon|)
        self.kpsi = 4.5            # (29/10/2026) la de arranque del programa
        self.kr = 0.6
        self.fuente = "GIROSCOPO"  # (29/10/2026) la de arranque del programa
        self.giros = {}            # (Kpsi, Kr, |escalon|) -> [validos, cumplen]
        # (fase 19) la altura: postura en vigor y cuenta de cambios por (de, a, tabla, rampa)
        self.alt = "SUELTAS"
        self.cambios = {}          # (de, a, tabla, rampa s) -> [validos, cumplen]
        self.mando = ""            # (fase 20) sufijo con el modo, el estado y el enlace del mando (linea C)

    # ------------------------------------------------------------------ rx
    def rx(self, text):
        self._buf += text
        salida = []
        while "\n" in self._buf:
            linea, self._buf = self._buf.split("\n", 1)
            linea = ANSI.sub("", linea).rstrip("\r")
            r = self._linea(linea)
            if r:
                salida.append(r)
        return "".join(s + "\r\n" for s in salida)

    # -------------------------------------------------------------- lineas
    def _linea(self, l):
        # --- arranque, reinicios y panicos: siempre a la vista, tal cual
        if l.startswith("ESP-ROM") or l.startswith("rst:"):
            self._reiniciar()
            return "!!! LA PLACA SE HA REINICIADO: " + l.strip()
        if any(k in l for k in ("Guru Meditation", "Backtrace:", "abort() was called", "Rebooting...")):
            return "!!! " + l
        if "app_main termina" in l:
            self._reiniciar()
            self.estado = "REPOSO"
            return ("\r\n===================== VEGA LISTO =====================\r\n"
                    "(fase 20) Ventana de 8 s: una tecla = modo MANUAL (siguiente: i); si no, arranque autonomo")
        r20 = self._fase20(l)
        if r20 is not None:
            return r20 or None
        if "DESCARTADOS" in l:
            m = re.search(r"DESCARTADOS (\d+) bytes", l)
            if m and int(m.group(1)) <= 3:
                return "[!] TECLA PERDIDA: la pulsaste antes de tiempo. Repitela."
            return None

        # --- lineas de informe periodicas: alimentan el estado, no se ven
        m = re.search(r"robot: A n \d+ \| t [\d.]+ s \| ([A-Z]+)", l)
        if m:
            self.estado = m.group(1)
            return self._estado_periodico()
        m = re.search(r"robot: B n \d+ .*?servos S1 (\d+) us S2 (\d+) us.*?\| bat ([\d.]+) V", l)
        if m:
            self.patas = int(m.group(1)) > 0 and int(m.group(2)) > 0
            self.bat = _f(m, 3)
            # (fase 15) la tasa REAL de la IMU y el retardo, para la linea de estado
            mi = re.search(r"IMU ([\d.]+) Hz \(pedidos (\d+)\)", l)
            if mi:
                self.imu_real = _f(mi, 1)
            ml = re.search(r"lat max (\d+) us \(1 s\)", l)
            if ml:
                self.lat_max = int(ml.group(1))
            mb = re.search(r"bno lat (-?\d+)\.\.(-?\d+) us", l)
            if mb:
                self.bno_lat = (int(mb.group(1)), int(mb.group(2)))
            return None
        m = re.search(r"robot: I n \d+ .*?giro ([\d.]+) Hz", l)
        if m:
            self.giro_real = _f(m, 1)
            return None
        if re.search(r"robot: (I|M) n \d+", l):
            return None

        # --- en equilibrio: la linea viva
        m = re.search(r"EQ n (\d+) \| t ([\d.]+) s .*?th0 ([-+\d.]+) \| err ([-+\d.]+) \[([-+\d.]+) ([-+\d.]+)\].*?"
                      r"u ([-+\d.]+) \[.*?\] V techo [\d.]+ sat (\d+)", l)
        if m:
            self.n_eq += 1
            mt = re.search(r"\| T (\d+)$", l)          # (fase 15) pulso en marcha
            en_pulso = mt is not None and int(mt.group(1)) > 0
            if self.n_eq % 5:
                return None                      # 2 lineas por segundo
            err = _f(m, 4)
            # (fase 16) posicion x y su referencia, en cm (linea EQ n de 0cdf950+fase 16)
            mx = re.search(r"\| x ([-+\d.]+) xref ([-+\d.]+) cm dx max [\d.]+ \| pos (\w+) ([\d.]+)", l)
            ms = re.search(r"\| seg (\d+) \|", l)
            pos = ""
            if mx:
                dx = _f(mx, 1) - _f(mx, 2)
                pos = " | x %+5.1f cm (ref %+.1f, dx %+.1f)%s" % (
                    _f(mx, 1), _f(mx, 2), dx, " FUERA DE 3 cm" if abs(dx) > 3.0 else "")
                pos += " | %s" % ("Kx %s" % mx.group(4) if mx.group(3) == "Kx" else "th0 auto")
            if ms and int(ms.group(1)) > 0:
                pos += " | SEGUIMIENTO %s" % ms.group(1)
            # (fase 17) compensacion y estimador en vigor
            mc = re.search(r"\| comp (\w+) Uf ([\d.]+) V uc ([-+\d.]+) act (\d+) % \| vel (\w+)", l)
            if mc:
                self.comp, self.uf, self.vel = mc.group(1), _f(mc, 2), mc.group(5)
                if self.comp == "on":
                    pos += " | COMP %.2f V (empuja %s %%)" % (self.uf, mc.group(4))
                if self.vel == "10p":
                    pos += " | VEL 10p"
            # (fase 18) rumbo: error, referencia y el giro mandado
            mr = re.search(r"\| rumbo (\w+) psi ([-+\d.]+) ref ([-+\d.]+) e ([-+\d.]+) max ([\d.]+) gr \| "
                           r"ug rms ([\d.]+) \[([-+\d.]+) ([-+\d.]+)\] V tope (\d+) presu (\d+) .*?\| GIRO (\d+)", l)
            if mr:
                if mr.group(1) == "off":
                    pos += " | RUMBO libre (G apagada)"
                else:
                    pos += " | RUMBO e %+5.1f gr (ref %+.0f) giro %+.2f..%+.2f V%s%s" % (
                        _f(mr, 4), _f(mr, 3), _f(mr, 7), _f(mr, 8),
                        " SIN PRESUPUESTO" if int(mr.group(10)) > 0 else "",
                        (" | ESCALON %s" % mr.group(11)) if int(mr.group(11)) > 0 else "")
            # (fase 19) postura de las patas y la rampa en marcha
            ma = re.search(r"\| ALT (\w+) lam ([\d.]+) th0b ([-+\d.]+) seg (\d+) \|", l)
            if ma:
                self.alt = ma.group(1) if ma.group(1) != "RAMPA" else self.alt
                if ma.group(1) == "RAMPA":
                    pos += " | PATAS MOVIENDOSE %.0f %%" % (100.0 * _f(ma, 2))
                else:
                    pos += " | ALTURA %s" % ma.group(1)
            return "  EQ %5.1f s | inclinacion %+5.1f gr %s | ruedas %+5.2f V | th0 %+.1f%s%s%s" % (
                _f(m, 2), err, self._barra(err), _f(m, 7), _f(m, 3),
                " | SATURADO" if int(m.group(8)) > 0 else "",
                (" | PULSO T%s grabando" % mt.group(1)) if en_pulso else "", pos)

        # --- (fase 19) la altura
        r19 = self._fase19(l)
        if r19:
            return r19

        # --- (fase 18) rumbo mandado
        r18 = self._fase18(l)
        if r18:
            return r18

        # --- (fase 17) ensayo de arranque (ARR), compensacion y estimador (F17)
        r17 = self._fase17(l)
        if r17:
            return r17

        # --- (fase 16) termino de posicion, escalon E y seguimiento EQ POS
        r16 = self._fase16(l)
        if r16:
            return r16

        # --- (fase 15) tasa de la IMU, pulso T
        r15 = self._fase15(l)
        if r15:
            return r15

        # --- avisos que deciden algo
        if "robot: ARMADO:" in l:
            self.estado = "ARMADO"
            return "[OK] ARMADO: motores SIN fuerza. Siguiente: s"
        if "robot: patas:" in l and "enganchada" in l:
            self.patas = True
            self.alt = "NOMINAL"                 # (fase 19) enganchar = la nominal
            return "[OK] PATAS sujetas en su posicion normal. Siguiente: robot de pie en el suelo, g"
        if "LAZO CERRADO" in l:
            self.estado = "LAZO"
            return ("[OK] LAZO: ruedas RIGIDAS (modo angulo, todavia NO equilibra).\r\n"
                    "     Siguiente: pon el robot en el punto en que no pesa y pulsa e")
        if "EQ r:" in l and "midiendo" in l:
            return "[..] r: RUEDALO 10 cm HACIA DELANTE ahora (3 s)"
        if "EQ e:" in l and "midiendo" in l:
            return "[..] e: midiendo 1 s, NO lo muevas"
        m = re.search(r"EQ e \| th0 ([-+\d.]+) gr .*\| (ACEPTADO|RECHAZADO.*)$", l)
        if m:
            if m.group(2) == "ACEPTADO":
                self.th0 = _f(m, 1)
                return "[OK] PUNTO DE EQUILIBRIO guardado: %+.1f gr. Siguiente: q (con Kp %.0f)" % (self.th0, self.kp)
            return "[NO] e RECHAZADA: " + m.group(2).replace("RECHAZADO: ", "") + ". Repite e."
        m = re.search(r"EQ r \|.*coincide con EQ_SIGNO_INICIAL: ([^|]+)", l)
        if m:
            return "[%s] r: los signos de las ruedas coinciden con los guardados: %s" % (
                "OK" if m.group(1).strip() == "si" else "NO", m.group(1).strip())
        m = re.search(r"EQ auto-th0 \| ([\d.]+)", l)
        if m:
            return "[..] th0 AUTOMATICO: %s" % ("APAGADO" if float(m.group(1)) == 0 else m.group(1))
        m = re.search(r"EQ rumbo \| sujecion de rumbo (\w+)", l)
        if m:
            return "[..] SUJECION DE RUMBO: %s" % m.group(1)
        m = re.search(r"EQ ganancias \| Kp ([\d.]+) V/rad Kd ([\d.]+) Kv ([\d.]+)", l)
        if m:
            self.kp, self.kd, self.kv = _f(m, 1), _f(m, 2), _f(m, 3)
            return "[..] FUERZA Kp %.0f | FRENO Kd %.2f | Kv %.2f" % (self.kp, self.kd, self.kv)
        m = re.search(r"EQ ENTRA \| Kp ([\d.]+) V/rad Kd ([\d.]+) Kv ([\d.]+)", l)
        if m:
            self.kp, self.kd, self.kv = _f(m, 1), _f(m, 2), _f(m, 3)
            self.eq = True
            self.n_eq = 0
            mi = re.search(r"\| imu (\d+) Hz \| pulso T ([-+\d.]+) V", l)   # (fase 15)
            if mi:
                self.imu_hz, self.pulso_v = int(mi.group(1)), _f(mi, 2)
            ma = re.search(r"auto-th0 ([\d.]+)", l)
            extra = ("\r\n     IMU %d Hz | pulso T %+.1f V 150 ms | auto-th0 %s"
                     % (self.imu_hz, self.pulso_v, ma.group(1) if ma else "?")) if mi else ""
            mp = re.search(r"\| pos (.*)$", l)                               # (fase 16)
            if mp:
                extra += "\r\n     POSICION: %s" % mp.group(1).strip()
            return ("\r\n######## EQUILIBRIO ACTIVO | Kp %.0f  Kd %.2f  Kv %.2f ########%s\r\n"
                    "     Las ruedas ya se mueven solas. m para marcar, T para un pulso (espera 2 s), "
                    "q para acabar la tirada."
                    % (self.kp, self.kd, self.kv, extra))
        if "EQ FIN" in l:
            self.eq = False
            return self._fin(l)
        if "CORTE" in l and ("CORTE AUTOMATICO" in l or "perro guardian" in l):
            self.eq = False
            self.estado = "ARMADO"
            motivo = l.split("robot:", 1)[-1].strip()
            motivo = re.sub(r"\(valor[^)]*\)", "", motivo)
            motivo = motivo.split(". Los dos motores")[0]
            return ("!!!!!!!! CORTE: %s\r\n"
                    "!!!!!!!! El robot queda SIN fuerza (recogelo). Para seguir: g, y luego q" % motivo)
        if "RECHAZADO" in l:
            m = re.search(r"EQ (\w) RECHAZADO: (.*?)(\(valor.*)?$", l)
            if m:
                return "[NO] tecla %s RECHAZADA: %s" % (m.group(1), m.group(2).strip())
            return "[NO] " + l.split("robot:", 1)[-1].strip()
        if "orden rechazada: el ensayo de arranque (M) va en LAZO" in l:
            # (fase 17, log 261028-155108) el texto del programa decia "i, s, g primero" y con el robot
            # en ARMADO solo faltaba g: se dice lo que falta segun el estado, y que la Z no se toca
            if self.estado == "ARMADO":
                falta = "las ruedas estan SIN FUERZA (ARMADO). Pulsa g, espera [OK] LAZO y M otra vez"
            elif self.estado == "REPOSO":
                falta = "no esta armado. Pulsa i, s, g y M"
            elif self.eq:
                falta = "estas equilibrando. q para salir (con la mano) y M"
            else:
                falta = "espera a que el estado sea LAZO y M otra vez"
            return "[NO] M RECHAZADA: %s. NO pulses Z: sigue elegido %s" % (falta, self.arr_obj)
        if "orden rechazada:" in l:               # (fase 17) antes no salia en pantalla
            return "[NO] " + l.split("robot:", 1)[-1].strip()
        m = re.search(r"MARCA (\d+) \|", l)
        if m:
            return "[--] MARCA %s" % m.group(1)
        if "i2c.master: this port has not been initialized" in l:
            return None                          # sale en TODOS los arranques y es inofensivo (el vigilante usa el bus antes de que lo abra la clase AS5600)
        if re.match(r"E \(\d+\)", l):
            return "!!! ERROR: " + l
        return None

    # ---------------------------------------------- (fase 19) < > = * / 7 e
    def _fase19(self, l):
        """Lineas nuevas de la fase 19: banner, rampa de las patas, tabla, tomas e en equilibrio, pendulo
        y las dos lineas del seguimiento EQ ALT k / QUIETO."""
        m = re.search(r"FASE 19 ALTURA \| (.*)$", l)
        if m:
            return "[..] FASE 19: " + m.group(1)
        m = re.search(r"ALT rampa (\d+) \| (\w+) -> (\w+) \| .*?\| ([\d.]+) s \(([\d.]+) s para todo baja <-> alta\) \| "
                      r"([^|]+)\| tabla (\w+)", l)
        if m:
            self.alt = "RAMPA"
            return "[..] PATAS %s -> %s en %s s (tabla %s): %s" % (m.group(2), m.group(3), m.group(4), m.group(7),
                                                                   m.group(6).strip())
        m = re.search(r"ALT llega (\d+) \| postura (\w+) \| L (\d+) us R (\d+) us", l)
        if m:
            self.alt = m.group(2)
            sig = ("espera la linea del CAMBIO (5 s), la mano cerca" if self.eq
                   else "mide la altura con la regla, o 7 para el pendulo")
            return "[OK] PATAS en %s (L %s R %s us). Siguiente: %s" % (m.group(2), m.group(3), m.group(4), sig)
        m = re.search(r"ALT PARADA (\d+) \| rampa congelada al (\d+) % \(([^)]*)\)", l)
        if m:
            self.alt = "INTERMEDIA"
            return ("[!!] RAMPA CONGELADA al %s %% (%s): las patas se quedan AHI. < o > para salir de ahi"
                    % (m.group(2), m.group(3)))
        m = re.search(r"ALT rampa \| ([\d.]+) s para todo", l)
        if m:
            return "[..] RAMPA: %s s de baja a alta (la mitad de una postura a la de al lado)" % m.group(1)
        m = re.search(r"ALT tabla \| modo (\w+) \| (.*)$", l)
        if m:
            return "[..] TABLA %s | %s" % (m.group(1), m.group(2))
        m = re.search(r"EQ ALT tabla \| (\w+) \| postura (\w+) \| th0 base ([-+\d.]+) -> ([-+\d.]+) gr \(([^)]*)\) \| "
                      r"Kd ([\d.]+) -> ([\d.]+) \(([^)]*)\)", l)
        if m:
            return ("[..] TABLA (%s) en %s: th0 %s -> %s gr (%s) | Kd %s -> %s (%s)"
                    % (m.group(1), m.group(2), m.group(3), m.group(4), m.group(5), m.group(6), m.group(7), m.group(8)))
        m = re.search(r"EQ e POSTURA (\w+): midiendo", l)
        if m:
            return "[..] e: midiendo el pitch de %s 1 s (equilibrando), NO lo toques" % m.group(1)
        m = re.search(r"EQ e POSTURA (\w+) \| pitch medio ([-+\d.]+) gr desv ([\d.]+) .*?roll medio ([-+\d.]+) gr .*?"
                      r"tabla th0 \w+ ([-+\d.]+) gr \(media de (\d+) tomas\) \| (ACEPTADO|RECHAZADO.*)$", l)
        if m:
            if m.group(7) == "ACEPTADO":
                return ("[OK] th0 de %s: %s gr (desv %s, roll %s gr) | en la tabla %s gr con %s tomas. "
                        "Siguiente: e otra vez hasta 3 tomas, luego =" % (m.group(1), m.group(2), m.group(3),
                                                                          m.group(4), m.group(5), m.group(6)))
            return "[NO] e RECHAZADA (%s): %s" % (m.group(1), m.group(7).replace("RECHAZADO: ", ""))
        m = re.search(r"PEND (\d+) \| postura (\w+) \(L", l)
        if m:
            return "[..] PENDULO %s en %s: 12 s YA. Empuja el cuerpo ~10 gr y SUELTALO; no lo toques" % (
                m.group(1), m.group(2))
        m = re.search(r"PEND (\d+) \| postura (\w+) \| NO VALE: ([^|]+)\|", l)
        if m:
            return "[NO] PENDULO %s en %s NO VALE: %s. Empujalo algo mas y repite 7" % (
                m.group(1), m.group(2), m.group(3).strip())
        m = re.search(r"PEND (\d+) \| postura (\w+) \| medias oscilaciones (\d+) .*?\| T ([\d.]+) s .*?omega0 ([\d.]+) rad/s "
                      r"\| l = g/omega0\^2 ([\d.]+) m .*?\(([\d.]+) Hz\) \| ([^|]+)\|", l)
        if m:
            return ("[OK] PENDULO %s en %s: T %s s, omega0 %s rad/s, l %s m (%s medias, %s Hz) | %s"
                    % (m.group(1), m.group(2), m.group(4), m.group(5), m.group(6), m.group(3), m.group(7),
                       m.group(8).strip()))
        m = re.search(r"PEND 7 RECHAZADO: (.*)$", l)
        if m:
            return "[NO] tecla 7 RECHAZADA: " + m.group(1)
        m = re.search(r"ALT (.) RECHAZADO: (.*)$", l)
        if m:
            return "[NO] tecla %s RECHAZADA: %s" % (m.group(1), m.group(2))
        m = re.search(r"EQ ([<>=]) RECHAZADO: (.*?)(\(valor.*)?$", l)
        if m:
            return "[NO] tecla %s RECHAZADA: %s" % (m.group(1), m.group(2).strip())
        m = re.search(r"EQ ALT (\d+) QUIETO empezado \| postura (\w+)", l)
        if m:
            return "[..] QUIETO %s en %s: 30 s, SUELTA el robot (la mano cerca)" % (m.group(1), m.group(2))
        m = re.search(r"EQ ALT (\d+) \| (\w+) -> (\w+) \| rampa ([\d.]+) s .*?tabla (\w+) \| err max rampa ([\d.]+) "
                      r"despues ([\d.]+) gr \| asentado en \d+ gr a ([\d.]+) s .*?salto ([-+\d.]+)\) \| Kd ([\d.]+) -> "
                      r"([\d.]+) \| roll ([-+\d.]+) .*?cambio max ([\d.]+) .*?sat ([\d.]+) % \| dx max ([\d.]+) .*?\| "
                      r"(CUMPLE|NO CUMPLE|INTERRUMPIDO[^(]*)", l)
        if m:
            v = m.group(16).strip()
            clave = (m.group(2), m.group(3), m.group(5), round(_f(m, 4), 1))
            if not v.startswith("INTERRUMPIDO"):
                c = self.cambios.setdefault(clave, [0, 0])
                c[0] += 1
                if v == "CUMPLE":
                    c[1] += 1
            cuenta = self.cambios.get(clave, [0, 0])
            ok = "OK" if v == "CUMPLE" else ("!!" if v.startswith("INTERRUMPIDO") else "NO")
            aviso = ""
            if _f(m, 13) > 2.0:
                aviso = "\r\n[!!] se ha ladeado %s gr durante el cambio: apuntalo (reparto L/R)" % m.group(13)
            if _f(m, 14) > 0:
                aviso += "\r\n[!!] ha saturado %s %% de las pasadas en el cambio: avisa" % m.group(14)
            sig = ("la tirada se ha cortado: recoge el robot y avisa si no lo has parado tu" if ok == "!!"
                   else "30 s quieto (sale QUIETO)")
            return ("[%s] CAMBIO %s %s -> %s (%s s, tabla %s): err max rampa %s / despues %s gr, asentado %s s, "
                    "salto th0 %s gr, Kd %s -> %s, roll cambio max %s gr, sat %s %%, dx %s cm -> %s | asi %d de %d "
                    "cumplen. Siguiente: %s%s"
                    % (ok, m.group(1), m.group(2), m.group(3), m.group(4), m.group(5), m.group(6), m.group(7),
                       m.group(8), m.group(9), m.group(10), m.group(11), m.group(13), m.group(14), m.group(15), v,
                       cuenta[1], cuenta[0], sig, aviso))
        m = re.search(r"EQ ALT (\d+) QUIETO \| ([\d.]+) s de \d+ \| postura (\w+) \(([^)]*)\) \| Kd ([\d.]+) \| "
                      r"pitch rms ([\d.]+) max ([\d.]+) gr \| dx max ([\d.]+) rms ([\d.]+) cm \| roll medio ([-+\d.]+) gr "
                      r"\| sat ([\d.]+) % \| (CUMPLE|NO CUMPLE|INTERRUMPIDO[^(]*)", l)
        if m:
            v = m.group(12).strip()
            return ("[%s] QUIETO %s en %s (%s, Kd %s): %s s, pitch rms %s gr (max %s), dx max %s cm, roll %s gr -> %s"
                    % ("OK" if v == "CUMPLE" else ("!!" if v.startswith("INTERRUMPIDO") else "NO"), m.group(1),
                       m.group(3), m.group(4), m.group(5), m.group(2), m.group(6), m.group(7), m.group(8),
                       m.group(10), v))
        return None

    def _fin19(self, l):
        """(fase 19) la postura de la tirada (EQ FIN)."""
        m = re.search(r"\| altura (\w+) tabla (\w+)$", l)
        if not m:
            return ""
        return "\r\n   ALTURA %s | tabla %s" % (m.group(1), m.group(2))

    # ------------------------------------------- (fase 18) 0 3 4 5 6 C V . , I
    def _fase18(self, l):
        """Lineas nuevas de la fase 18: rumbo pedido / aplicado, las dos lineas del seguimiento
        EQ GIRO, ganancias y fuente del rumbo, la prueba u con el yaw y el banner de arranque."""
        m = re.search(r"FASE 18 RUMBO MANDADO \| (.*)$", l)
        if m:
            return "[..] FASE 18: " + m.group(1).split(" | CORTE_GIRO")[0]
        m = re.search(r"EQ giro pedido \| desfase ([-+]\d+) gr .*?\((.*?)\)", l)
        if m:
            return "[..] RUMBO pedido %s gr (%s): espera a [OK] RUMBO" % (m.group(1), m.group(2))
        m = re.search(r"EQ giro ref \| desfase ([-+]\d+) gr \(antes ([-+]\d+)\) \| rumbo de entrada ([-+\d.]+) gr -> "
                      r"referencia ([-+\d.]+) gr \| escalon ([-+]\d+) gr .*?EQ GIRO (\d+)", l)
        if m:
            return ("[OK] RUMBO: escalon %s gr (de %s a %s) -> referencia %s gr. NO lo toques (la mano cerca): "
                    "la linea del escalon sale a los 6 s y la del sostenido a los 36 s"
                    % (m.group(5), m.group(2), m.group(1), m.group(4)))
        m = re.search(r"EQ GIRO (\d+) \| escalon ([-+\d.]+) gr .*?Kpsi ([\d.]+) Kr ([\d.]+) \| llega a 2 gr ([^|]+) \| "
                      r"asentado en 2 gr ([^|]+) \| sobrepaso ([\d.]+) gr \((\d+) %\) \| cruza 180 (\w+) .*?"
                      r"pitch rms ([\d.]+) .*?sat ([\d.]+) % tope ([\d.]+) % presu ([\d.]+) % \| dx max ([\d.]+) cm \| "
                      r"(CUMPLE|NO CUMPLE|INTERRUMPIDO[^(]*)", l)
        if m:
            esc = abs(_f(m, 2))
            veredicto = m.group(15).strip()
            clave = (_f(m, 3), _f(m, 4), esc)
            if esc >= 1.0 and not veredicto.startswith("INTERRUMPIDO"):
                c = self.giros.setdefault(clave, [0, 0])
                c[0] += 1
                if veredicto == "CUMPLE":
                    c[1] += 1
            cuenta = self.giros.get(clave, [0, 0])
            ok = "OK" if veredicto == "CUMPLE" else ("!!" if veredicto.startswith("INTERRUMPIDO") else "NO")
            pitch = _f(m, 10)
            aviso = ""
            if pitch > 1.0:
                aviso = "\r\n[!!] el pitch se ha movido %.2f gr rms en el giro (criterio <= 1): NO subas el giro, avisa" % pitch
            elif _f(m, 13) > 0:
                aviso = "\r\n[!!] el equilibrio se ha comido el giro %s %% de las pasadas (presupuesto): avisa" % m.group(13)
            return ("[%s] ESCALON %s de %s gr (Kpsi %s Kr %s): llega %s, asentado %s, sobrepaso %s %%, cruza 180 %s, "
                    "pitch rms %s gr, saturado %s %%, dx %s cm -> %s | con estas ganancias %d de %d cumplen. "
                    "Siguiente: espera 30 s quieto (sostenido)%s"
                    % (ok, m.group(1), m.group(2), m.group(3), m.group(4), m.group(5).strip(), m.group(6).strip(),
                       m.group(8), m.group(9), m.group(10), m.group(11), m.group(14), veredicto,
                       cuenta[1], cuenta[0], aviso))
        m = re.search(r"EQ GIRO (\d+) SOSTENIDO \| ([\d.]+) s de \d+ .*?e max ([\d.]+) rms ([\d.]+) media ([-+\d.]+) gr "
                      r".*?pitch rms ([\d.]+) gr .*?dx max ([\d.]+) cm \| (CUMPLE|NO CUMPLE|INTERRUMPIDO[^(]*)", l)
        if m:
            v = m.group(8).strip()
            return ("[%s] SOSTENIDO %s: %s s, error max %s gr (rms %s, media %s), pitch rms %s gr, dx %s cm -> %s"
                    % ("OK" if v == "CUMPLE" else ("!!" if v.startswith("INTERRUMPIDO") else "NO"), m.group(1),
                       m.group(2), m.group(3), m.group(4), m.group(5), m.group(6), m.group(7), v))
        m = re.search(r"EQ giro ganancias \| Kpsi ([\d.]+) V/rad .*?Kr ([\d.]+) V/\(rad/s\) \| fuente (\w+)(.*)$", l)
        if m:
            self.kpsi, self.kr, self.fuente = _f(m, 1), _f(m, 2), m.group(3)
            tope = " (ya estaba en el tope/suelo)" if "ya estaba" in m.group(4) else ""
            return "[..] GIRO: Kpsi %.1f | Kr %.2f | fuente %s%s" % (self.kpsi, self.kr, self.fuente, tope)
        m = re.search(r"EQ giro fuente \| (\w+) \((.*?)\)", l)
        if m:
            self.fuente = m.group(1)
            return "[..] FUENTE DEL RUMBO: %s (%s). Se aplica al entrar con q" % (m.group(1), m.group(2))
        m = re.search(r"IMU u (\d+) \| FINAL pitch ([-+\d.]+) roll ([-+\d.]+) yaw ([-+\d.]+) gr \| CAMBIO pitch ([-+\d.]+) "
                      r"roll ([-+\d.]+) gr \| PICO gx ([-+\d.]+) gy ([-+\d.]+) gz ([-+\d.]+) rad/s .*?CAMBIO yaw ([-+\d.]+) gr "
                      r"yaw_g ([-+\d.]+) gr", l)
        if m:
            return ("[..] PRUEBA u %s: CAMBIO yaw %s gr (giroscopo %s) | pico gz %s rad/s | (pitch %s, roll %s) | "
                    "girado a SU izquierda tiene que dar los dos +"
                    % (m.group(1), m.group(10), m.group(11), m.group(9), m.group(5), m.group(6)))
        if "PRUEBA DE SIGNOS u" in l:
            return "[..] PRUEBA u: 3 s de captura YA. Gira el robot y dejalo quieto hasta que salga la linea"
        return None

    def _fin18(self, l):
        """(fase 18) el rumbo de la tirada (EQ FIN)."""
        m = re.search(r"\| rumbo (\w+) fuente (\w+) Kpsi ([\d.]+) Kr ([\d.]+) \| e rumbo rms ([\d.]+) max ([\d.]+) gr \| "
                      r"ug rms ([\d.]+) V \| giro tope ([\d.]+) % presu ([\d.]+) %", l)
        if not m:
            return ""
        return ("\r\n   RUMBO %s (%s, Kpsi %s Kr %s): error rms %s gr, max %s gr | giro en su tope %s %% | "
                "sin presupuesto %s %%" % (m.group(1), m.group(2), m.group(3), m.group(4), m.group(5), m.group(6),
                                           m.group(8), m.group(9)))

    # --------------------------------------------- (fase 17) Z M O 8 9 W
    def _fase17(self, l):
        """Lineas nuevas de la fase 17: ensayo de arranque (ARR rueda / INICIO / k / FIN)
        y la configuracion de la compensacion (F17 comp) y del estimador (F17 vel)."""
        if "ARR rueda RECHAZADO" in l:
            return "[NO] Z RECHAZADA: hay un ensayo de arranque en marcha (espera a la linea de fin o ESPACIO)"
        m = re.search(r"ARR rueda \| ([A-Z0-9 ]+?) \((.*?)\) \| M lanza", l)
        if m:
            antes, self.arr_obj = self.arr_obj, m.group(1)
            # (log 261028-155108) Z es un ciclo FOC1 -> FOC2 -> LAS DOS -> FOC1: una Z de mas
            # con el robot en el suelo dejo elegida una rueda sola y M la lanzo en el suelo
            ojo = ""
            if antes == "LAS DOS" and self.arr_obj != "LAS DOS":
                ojo = ("\r\n[!!] OJO: has pasado de LAS DOS a %s, que es para el robot EN EL AIRE. Si esta en el suelo: "
                       "Z Z hasta que diga LAS DOS, y entonces M" % self.arr_obj)
            return "[..] ENSAYO DE ARRANQUE elegido: %s (%s). Siguiente: M%s" % (m.group(1), m.group(2), ojo)
        m = re.search(r"ARR INICIO \| ([A-Z0-9 ]+?) \| ([^|]+)\|", l)
        if m:
            return ("[..] ARRANQUE %s (%s): 6 rampas + - + - + -, cada una sube a 20 mV hasta que gira y baja hasta que "
                    "se para. NO toques la rueda (en el suelo: la mano encima sin empujar). ESPACIO lo corta"
                    % (m.group(1), m.group(2).strip()))
        m = re.search(r"ARR (\d+) \| ([A-Z0-9 ]+?) \| sentido ([-+]\d) \| NO ARRANCA hasta ([\d.]+) V", l)
        if m:
            return ("[!!] rampa %s/6 %s (%s): NO arranca hasta %s V. Si la rueda esta frenada por algo, ESPACIO y "
                    "mira; si no, avisa" % (m.group(1), m.group(2), "adelante" if m.group(3) == "+1" else "atras",
                                            m.group(4)))
        m = re.search(r"ARR (\d+) \| ([A-Z0-9 ]+?) \| sentido ([-+]\d) \| arranca ([\d.]+) V a ([\d.]+) s \| "
                      r"para ([\d.]+) V([^|]*)\| histeresis ([-\d.]+) V \| ruido w reposo ([\d.]+) rad/s", l)
        if m:
            # (log 261028-155108) el "ruido en reposo" de las rampas 2-6 se mide justo despues de
            # la anterior y lleva su cola (0,24-0,67 rad/s): solo el de la rampa 1 es la rueda quieta
            ruido = (" | ruido de w quieta %s rad/s" % m.group(9)) if m.group(1) == "1" else ""
            return ("[OK] rampa %s/6 %s %s: ARRANCA a %s V, SE PARA a %s V (histeresis %s V)%s%s"
                    % (m.group(1), m.group(2), "adelante" if m.group(3) == "+1" else "atras", m.group(4), m.group(6),
                       m.group(8), " (siguio girando hasta 0 V)" if "inercia" in m.group(7) else "", ruido))
        m = re.search(r"ARR FIN \| ([A-Z0-9 ]+?) \| ([^|]+) \| rampas (\d+) de (\d+) \|.*?media arranca \+ ([-\d.]+) "
                      r"- ([-\d.]+) V \| media para \+ ([-\d.]+) - ([-\d.]+) V \| ruido w max ([\d.]+) rad/s", l)
        if m:
            obj, fin = m.group(1), m.group(2).strip()
            completa = fin == "completa"
            if completa:
                self.arr_series[obj] = self.arr_series.get(obj, 0) + 1
            if not completa:
                sig = "si salto el corte de recorrido no es un fallo: M otra vez (Z si quieres cambiar de rueda)"
            elif obj == "FOC1":
                sig = "Z (FOC2) y M"
            elif obj == "FOC2":
                sig = "ESPACIO, robot de pie en el suelo, g, Z hasta LAS DOS, la mano encima y M"
            else:
                sig = "U_f ya puesta (linea siguiente). Bloque de la referencia de hoy: e, q, X y K K K K"
            v = lambda i: "sin dato" if m.group(i).startswith("-") else m.group(i)   # -1.000 = ninguna rampa valida
            return ("[%s] SERIE %s %s (%s de %s rampas): arranca media +%s / -%s V | se para media +%s / -%s V | "
                    "ruido w max %s rad/s\r\n     series completas de %s: %d -> siguiente: %s"
                    % ("OK" if completa else "!!", obj, fin, m.group(3), m.group(4), v(5), v(6),
                       v(7), v(8), m.group(9), obj, self.arr_series.get(obj, 0), sig))
        m = re.search(r"F17 comp \| (.*)$", l)
        if m:
            mo = re.search(r"compensacion(?: de friccion)? (ENCENDIDA|APAGADA)", l)
            if mo:
                self.comp = "on" if mo.group(1) == "ENCENDIDA" else "off"
            mu = re.search(r"U_f ([\d.]+) V", l)
            if mu:
                self.uf = _f(mu, 1)
            return "[..] COMPENSACION: " + m.group(1).strip()
        m = re.search(r"F17 vel \| (.*)$", l)
        if m:
            self.vel = "10p" if "10 pasadas" in l else "lib"
            return "[..] ESTIMADOR: " + m.group(1).strip()
        return None

    def _fin17(self, l):
        """(fase 17) compensacion y estimador de la tirada (EQ FIN)."""
        m = re.search(r"\| comp act ([\d.]+) % cambios/s ([\d.]+) uc media ([-+\d.]+) V", l)
        mp = re.search(r"/ comp (\w+) Uf ([\d.]+) V / vel (\w+)", l)
        if not m or not mp:
            return ""
        return ("\r\n   FASE 17: compensacion %s (U_f %s V, empujando el %s %% de las pasadas, %s cambios de signo/s) | "
                "estimador %s" % (mp.group(1), mp.group(2), m.group(1), m.group(2), mp.group(3)))

    # --------------------------------------------- (fase 16) X K J B S R E
    def _fase16(self, l):
        """Lineas nuevas de la fase 16: termino de posicion (X), sus ganancias
        (K/J/B/S), la referencia (R, escalon E) y el seguimiento EQ POS."""
        m = re.search(r"EQ POS (\d+) \| acabo a los ([\d.]+) s: (.*)$", l)
        if m:
            return ("[!!] SEGUIMIENTO %s INTERRUMPIDO a los %s s (%s): no cuenta"
                    % (m.group(1), m.group(2), m.group(3).strip()))
        m = re.search(r"EQ POS (\d+) \| escalon ([-+\d.]+) cm .*?\| llega a 1 cm (en ([\d.]+) s|NO[^|]*) \| "
                      r"sobrepaso ([\d.]+) cm \(([\d]+) %\) \| despues max ([\d.]+) cm .*?\| pos ([^|]+) \| ([^|]+)$", l)
        if m:
            ver = m.group(9).strip()
            kx = re.search(r"Kx ([\d.]+)", m.group(8))
            clave = ("E", kx.group(1) if kx else "?")
            c = self.escalones.setdefault(clave, [0, 0])
            if not ver.startswith("INTERRUMPIDO"):
                c[0] += 1
                if ver.startswith("CUMPLE"):
                    c[1] += 1
            llega = ("en %s s" % m.group(4)) if m.group(4) else "NO llega"
            return ("[%s] ESCALON %s cm (seguimiento %s, %s): llega a 1 cm %s | se pasa %s cm (%s %%) | "
                    "despues, max %s cm\r\n     %s | con este Kx: %d escalones, %d cumplen -> siguiente: %s"
                    % ("OK" if ver.startswith("CUMPLE") else "NO" if ver.startswith("NO") else "!!",
                       m.group(2), m.group(1), m.group(8).strip(), llega, m.group(5), m.group(6), m.group(7),
                       ver, c[0], c[1],
                       "espera quieto y E otra vez, o q" if ver.startswith("CUMPLE")
                       else "si se mece adelante y atras: J (menos Kx) antes de nada"))
        m = re.search(r"EQ POS (\d+) \| tras el pulso T (\d+) .*?\| max ([\d.]+) cm a ([\d.]+) s \| ([^|]+) \| "
                      r"fin dx ([-+\d.]+) cm .*?\| pos ([^|]+) \| ([^|]+)$", l)
        if m:
            ver = m.group(8).strip()
            return ("[%s] POSICION TRAS EL PULSO T%s: se aleja %s cm (a %s s), %s, acaba a %s cm | %s"
                    % ("OK" if ver.startswith("CUMPLE") else "NO" if ver.startswith("NO") else "!!",
                       m.group(2), m.group(3), m.group(4), m.group(5).strip(), m.group(6), ver))
        m = re.search(r"EQ pos xref \| ESCALON: xref ([-+\d.]+) cm \(x ([-+\d.]+)", l)
        if m:
            return ("[..] ESCALON: referencia a %s cm (estaba en %s). Midiendo hasta 14 s: NO lo toques "
                    "(la mano cerca)" % (m.group(1), m.group(2)))
        m = re.search(r"EQ pos xref \| AQUI: xref ([-+\d.]+) cm", l)
        if m:
            return "[OK] REFERENCIA de posicion fijada aqui (%s cm)" % m.group(1)
        m = re.search(r"EQ pos ganancias \| Kx ([\d.]+) gr/cm Kxd ([\d.]+) .*?factor ([\d.]+) .*?= \+([\d.]+) V/\(rad/s\)"
                      r".*?signo ([-+]\d)(.*)$", l)
        if m:
            self.kx, self.signo = _f(m, 1), int(m.group(5))
            resto = m.group(6).strip(" |")
            return ("[..] POSICION: Kx %s gr/cm | Kxd %s (factor %s; como +%s de Kv) | signo %s%s"
                    % (m.group(1), m.group(2), m.group(3), m.group(4), m.group(5), (" | " + resto) if resto else ""))
        if re.search(r"EQ pos \| termino de posicion ENCENDIDO \(th0", l):
            self.pos_on = True
            mb = re.search(r"th0 base ([-+\d.]+) gr \| xref ([-+\d.]+) cm .*?Kx ([\d.]+) gr/cm .*?signo ([-+]\d)", l)
            return ("[OK] TERMINO DE POSICION ENCENDIDO (th0 automatico parado): th0 base %s, ref %s cm, Kx %s, "
                    "signo %s.\r\n     Mira la x: si al separarse VUELVE, el signo vale; si SE VA MAS, ESPACIO, "
                    "S y repite" % (mb.group(1), mb.group(2), mb.group(3), mb.group(4)) if mb else
                    "[OK] TERMINO DE POSICION ENCENDIDO")
        if re.search(r"EQ pos \| termino de posicion APAGADO: vuelve", l):
            self.pos_on = False
            return "[OK] TERMINO DE POSICION APAGADO: vuelve el th0 automatico"
        m = re.search(r"EQ pos \| (pedido .*?) \(lo aplica", l)
        if m:
            return "[..] X: %s, espera el [OK]" % m.group(1)
        m = re.search(r"EQ pos \| (termino de posicion \w+)", l)
        if m:
            self.pos_on = "ENCENDIDO" in m.group(1)
            return "[..] X: %s al entrar con q" % m.group(1)
        return None

    def _fin16(self, l):
        """(fase 16) posicion de la tirada en el fin: |x - xref| max y rms."""
        m = re.search(r"\| dx max ([\d.]+) rms ([\d.]+) cm \| x fin ([-+\d.]+) xref ([-+\d.]+) cm \| "
                      r"th0 tope (\d+) \| pos (.*)$", l)
        if not m:
            return ""
        dmax = _f(m, 1)
        return ("\r\n   POSICION: |x - xref| max %.1f cm, rms %s cm (%s) | acaba en %s cm (ref %s) | th0 en su tope %s pasadas"
                "\r\n   modo: %s" % (dmax, m.group(2), "<= 3 cm, vale" if dmax <= 3.0 else "PASA DE 3 cm",
                                     m.group(3), m.group(4), m.group(5), m.group(6).strip()))

    # ------------------------------------------------- (fase 15) H, U, T
    def _fase15(self, l):
        """Lineas nuevas de la fase 15 (commit 0cdf950): tasa de la IMU (tecla H),
        amplitud del pulso (U) y el pulso de par (T) con su lectura."""
        if "IMU tasa" in l:
            if "RECHAZADO" in l:
                return ("[NO] H RECHAZADA: la tasa no se cambia en equilibrio. "
                        "Sal con q, pulsa H, espera el [OK] y vuelve a entrar con e, q")
            m = re.search(r"pedidos (\d+) Hz .*\| OK", l)
            if m:
                self.imu_hz = int(m.group(1))
                self.imu_real = self.giro_real = self.lat_max = self.bno_lat = None
                return ("[OK] IMU a %d Hz (vector de rotacion y giroscopo). La tasa REAL sale en la linea de "
                        "estado en 1-2 s. Siguiente: e, q" % self.imu_hz)
            m = re.search(r"pedida (\d+) Hz \(ahora (\d+)\)", l)
            if m:
                return "[..] IMU: pedida %s Hz (ahora %s). Espera el [OK]..." % (m.group(1), m.group(2))
            if "FALLO" in l:
                return "[NO] IMU: NO ha aceptado la tasa nueva y sigue en la de antes. PARA y trae el log"
        m = re.search(r"EQ pulso \| amplitud ([-+\d.]+) V", l)
        if m:
            self.pulso_v = _f(m, 1)
            return "[..] PULSO T: amplitud %+.1f V durante 150 ms (T lo dispara, en equilibrio)" % self.pulso_v
        m = re.search(r"EQ T (\d+) INICIO \| ([-+\d.]+) V", l)
        if m:
            return ("[..] PULSO T%s: %+.1f V a las ruedas. Grabando 4 s: NO lo toques (la mano cerca, sin rozar)"
                    % (m.group(1), _f(m, 2)))
        m = re.search(r"EQ T (\d+) \| la tirada acabo a los ([\d.]+) s del pulso: (.*)$", l)
        if m:
            return ("[!!] PULSO T%s INTERRUMPIDO a los %s s (%s): no cuenta. Si hubo corte: g, e, q y repite T"
                    % (m.group(1), m.group(2), m.group(3).strip()))
        if re.search(r"EQ T \d+ \| sin pasadas grabadas", l):
            return "[!!] PULSO sin datos grabados: no cuenta. Repite T"
        m = re.search(r"EQ T (\d+) \| A ([-+\d.]+) V .*?lado (\w+) .*?pico A ([\d.]+) gr a ([\d.]+) s \| "
                      r"rebote B ([\d.]+) gr a ([\d.]+) s \| B/A ([\d.]+) \| vuelve a 1 gr (en |NO \(sigue fuera a los )"
                      r"([\d.]+) s \| cruces (\d+) \| u max ([\d.]+) V sat (\d+) \| Kp ([\d.]+) Kd ([\d.]+) "
                      r".*?\| imu (\d+) Hz .*\| ([^|]+)$", l)
        if not m:
            return None
        k, amp = m.group(1), _f(m, 2)
        lado = "ATRAS" if m.group(3) == "atras" else "DELANTE"
        a, ta, b, tb, ba = _f(m, 4), _f(m, 5), _f(m, 6), _f(m, 7), _f(m, 8)
        vuelve = m.group(9).startswith("en")
        tv, cruces, umax, sat = _f(m, 10), int(m.group(11)), _f(m, 12), int(m.group(13))
        kd, hz = _f(m, 15), int(m.group(16))
        ver = m.group(17).strip()
        txt = ("[%s] PULSO T%s (%+.1f V, IMU %d Hz, Kd %.1f): se va %s %.1f gr (a %.2f s), "
               "REBOTE al otro lado %.1f gr (a %.2f s) -> B/A %.2f\r\n"
               "     vuelve a 1 gr: %s | cruces %d | ruedas max %.2f V%s"
               % ("OK" if ver.startswith("CUMPLE") else "NO" if ver.startswith("NO") else "!!", k, amp, hz, kd,
                  lado, a, ta, b, tb, ba, ("%.1f s" % tv) if vuelve else "NO en 4 s", cruces, umax,
                  " (llego al techo)" if sat > 0 else ""))
        if ver.startswith("A PEQUENO"):
            return (txt + "\r\n     A PEQUENO (< 2 gr): no cuenta. Si se ha recuperado limpio: U (mas amplitud) y T")
        if ver.startswith("INTERRUMPIDO"):
            return txt + "\r\n     INTERRUMPIDO: no cuenta. Si hubo corte: g, e, q y repite T"
        clave = (hz, kd, amp)
        cuenta = self.pulsos.setdefault(clave, [0, 0])
        cuenta[0] += 1
        if ver.startswith("CUMPLE"):
            cuenta[1] += 1
        sig = ("T otra vez cuando la barra este quieta" if cuenta[0] < 6 else
               "6 hechos: q y sigue con el bloque siguiente")
        return (txt + "\r\n     %s | con esta configuracion: %d validos, %d cumplen B/A <= 0,5 (hace falta 5 de 6)"
                      " -> siguiente: %s" % (ver, cuenta[0], cuenta[1], sig))

    # ---------------------------------------------------------- utilidades
    @staticmethod
    def _barra(err, ancho=10, tope=10.0):
        """Barra de -10 a +10 grados: el | es la vertical, el # la inclinacion."""
        pos = int(round(max(-tope, min(tope, err)) / tope * ancho))
        celdas = ["-"] * (2 * ancho + 1)
        celdas[ancho] = "|"
        celdas[ancho + pos] = "#"
        return "atras [" + "".join(celdas) + "] delante"

    def _siguiente(self):
        e = self.estado
        if e == "REPOSO":
            return "pulsa i"
        if e == "ARMADO":
            return "pulsa s (patas)" if not self.patas else "robot de pie en el suelo, pulsa g"
        if e == "ARRANCANDO":
            return "espera unos 2 s..."
        if e == "LAZO":
            if self.eq:
                return "equilibrando"
            if self.th0 is None:
                return "pon el robot en el punto en que no pesa y pulsa e"
            return "pulsa q para equilibrar (Kp %.0f, Kd %.2f)" % (self.kp, self.kd)
        return "-"

    def _estado_periodico(self):
        if self.eq:
            return None
        nombre = {"REPOSO": "REPOSO (nada encendido)", "ARMADO": "ARMADO (motores sin fuerza)",
                  "ARRANCANDO": "ARRANCANDO", "LAZO": "LAZO (ruedas rigidas, NO equilibra)",
                  "CALIBRANDO": "CALIBRANDO"}.get(self.estado, self.estado)
        txt = "ESTADO: %s | siguiente: %s" % (nombre, self._siguiente())
        if self.patas:                            # (fase 19) la postura de las patas
            txt += " | altura %s" % self.alt
        if self.estado in ("ARMADO", "LAZO"):     # (fase 17) lo que lanzaria M
            txt += " | ensayo M: %s" % self.arr_obj
        ahora = time.time()
        if txt != self.ult_estado_txt or ahora - self.ult_estado_t > 10:
            self.ult_estado_txt, self.ult_estado_t = txt, ahora
            bat = " | bateria %.2f V" % self.bat if self.bat else ""
            return "-- " + txt + bat + self.mando + self._imu_txt()
        return None

    def _imu_txt(self):
        """(fase 15) tasa de la IMU en vigor, la real y el retardo, para la linea de estado."""
        t = " | IMU %d Hz" % self.imu_hz
        if self.imu_real is not None:
            t += " (real %.0f" % self.imu_real + (", giro %.0f)" % self.giro_real if self.giro_real else ")")
        if self.lat_max is not None:
            t += " | despertar max %.1f ms" % (self.lat_max / 1000.0)
        if self.bno_lat is not None:
            t += " | BNO %.1f..%.1f ms" % (self.bno_lat[0] / 1000.0, self.bno_lat[1] / 1000.0)
        return t

    def _fin(self, l):
        g = lambda pat, d=0.0: (lambda m: _f(m, 1, d) if m else d)(re.search(pat, l))
        mm = re.search(r"motivo ([^|]+)", l)
        motivo = mm.group(1).strip() if mm else "?"
        dur = g(r"dur ([\d.]+) s")
        rms = g(r"err rms ([\d.]+)")
        emax = g(r"err rms [\d.]+ max ([\d.]+)")
        cps = g(r"cruces/s ([\d.]+)")
        sat = g(r"sat ([\d.]+) %")
        corte = motivo.startswith("CORTE")
        # Lectura automatica. CORREGIDO 27/10/2026 (tiradas del log 261027-200614):
        # el umbral de vaiven estaba en 2 cruces/s y el robot oscila a ~0,7-1 Hz
        # (1,3-1,9 cruces/s), asi que esas tiradas salian como LENTO y la
        # lectura mandaba subir Kp en vez del freno. Ahora: vaiven desde 1
        # cruce/s, y con Kp >= 12 (por encima de Kp_min calculado, 7,7-12,9) y
        # el freno por debajo de 1,2 la tecla es siempre d.
        wsm = abs(g(r"ws media ([-+\d.]+)"))
        # (27/10/2026, log 261027-202003) con freno (Kd >= 1,2) el vaiven
        # desaparece (0,2-0,5 cruces/s) y lo que acaba la tirada es que el robot
        # se va rodando cada vez mas deprisa (ws media 1-2 rad/s, recorrido o
        # saturacion): eso lo corrige Kv (26 par. 3), no Kp.
        deriva = self.kd >= KD_OBJETIVO_INICIAL and cps < 1.0 and (
            "CORTE_RECORRIDO" in motivo or "CORTE_SATURACION" in motivo or wsm >= 1.0)
        if "CORTE_RUMBO" in motivo:
            # (fase 18) el error de rumbo crecio 30 gr: signo del giro al reves o enganchado de lado
            lect, tecla = "EL RUMBO SE ESCAPA (gira al reves o algo lo engancha)", "NO repitas: para y avisa"
        elif "CORTE_GIRO" in motivo:
            lect, tecla = "GIRA sobre si mismo (una rueda empuja menos)", "repite; si vuelve a pasar, avisa"
        elif cps >= 10:
            lect, tecla = "ZUMBA (vibra rapido)", "D (menos freno); si sigue, F"
        elif cps >= 1.0 and emax >= 2.0:
            lect, tecla = "VAIVEN (oscila adelante y atras)", "d (mas freno)"
        elif deriva:
            lect, tecla = "SE VA RODANDO (deriva y acelera)", (
                "y (sube Kv)" if self.kv < 0.29 else "repite (th0 automatico ya corrige); si sigue, A")
        elif emax > 5.0 or corte:
            lect, tecla = "LENTO (se cae hacia un lado)", "f (mas fuerza)"
        elif rms <= 1.0 and emax <= 2.0 and sat <= 5.0 and dur >= 10.0:
            lect, tecla = "BIEN", "ninguna: para y avisa"
        else:
            lect, tecla = "casi (sin llegar a BIEN)", "repite la tirada (10 s, mano solo rozando)"
        if (self.kp >= 12.0 and self.kd < KD_OBJETIVO_INICIAL
                and not lect.startswith(("ZUMBA", "BIEN", "GIRA", "SE VA"))):
            tecla = "d (sube el FRENO hasta Kd 1.20 antes de tocar la fuerza)"
        if sat > 20.0:
            lect += " | SATURA mucho (%.0f %%): avisa" % sat
        return ("\r\n======== FIN DE TIRADA: %s | duro %.1f s ========\r\n"
                "   inclinacion: media %.1f gr, maxima %.1f gr | oscilaciones %.1f/s | saturado %.0f %%\r\n"
                "   LECTURA: %s  ->  siguiente tecla: %s\r\n"
                "   (Kp %.0f  Kd %.2f  Kv %.2f; para otra tirada: %s)%s"
                % (motivo, dur, rms, emax, cps, sat, lect, tecla, self.kp, self.kd, self.kv,
                   "g y luego q" if corte else "q", self._fin15(l, rms) + self._fin16(l) + self._fin17(l) + self._fin18(l)
                   + self._fin19(l)))

    def _fase20(self, l):
        """(fase 20) Lineas del mando Bluetooth y del arranque autonomo. La C solo
        alimenta el sufijo del estado; las demas se ven con su etiqueta."""
        if "robot:" not in l:
            return None
        cuerpo = l.split("robot:", 1)[1].strip()
        m = re.match(r"C n \d+ \| modo (\S+) est (\S+) \| enlace (\S+) gap (\d+)/(\d+) ms .*?\| tope ([\d.]+)", cuerpo)
        if m:
            self.mando = " | %s %s | mando %s (gap %s ms) | tope %s m/s" % m.group(1, 2, 3, 4, 6)
            return ""                              # consumida: no se ve
        if cuerpo.startswith("FASE 20 MANDO"):
            return "[..] " + cuerpo
        if cuerpo.startswith("AUTO ABORTADO") or cuerpo.startswith("MANDO MATAR") or cuerpo.startswith("MANDO CORTADO") \
                or cuerpo.startswith("MANDO DESACTIVADO"):
            return "[!!] " + cuerpo
        if cuerpo.startswith("AUTO EQUILIBRIO") or cuerpo.startswith("AUTO paso") or cuerpo.startswith("AUTO comprobado") \
                or cuerpo.startswith("AUTO -> MANUAL") or cuerpo.startswith("MANDO conectado") \
                or cuerpo.startswith("MANDO emparejado") or cuerpo.startswith("MANDO A:"):
            if cuerpo.startswith("AUTO EQUILIBRIO"):
                self.eq = True
            return "[OK] " + cuerpo
        if "RECHAZADO" in cuerpo and (cuerpo.startswith("MANDO") or cuerpo.startswith("AUTO")):
            return "[NO] " + cuerpo
        if cuerpo.startswith("AUTO: ") or cuerpo.startswith("MANDO desconectado") or "nadie en 60 s" in cuerpo:
            return "[NO] " + cuerpo
        if cuerpo.startswith("AUTO esperando erguido"):
            return "[..] " + cuerpo + "  -> sujetalo erguido y quieto"
        if cuerpo.startswith("AUTO ") or cuerpo.startswith("MANDO"):
            return "[..] " + cuerpo
        if cuerpo.startswith("CORTE_SEGUIMIENTO"):
            return "!!!!!!!! " + cuerpo
        return None

    def _fin15(self, l, rms):
        """(fase 15) tasa y retardo de la tirada, y si cumple el rms de 1 gr."""
        m = re.search(r"\| imu (\d+) Hz \| muestra max ([\d.]+) ms \| lat max (\d+) us \| auto-th0 ([\d.]+)", l)
        if not m:
            return ""
        return ("\r\n   IMU %s Hz | edad de la muestra max %s ms | despertar max %.1f ms | auto-th0 %s | "
                "rms %.2f gr: %s" % (m.group(1), m.group(2), int(m.group(3)) / 1000.0, m.group(4), rms,
                                     "<= 1 gr, vale" if rms <= 1.0 else "PASA DE 1 gr"))
