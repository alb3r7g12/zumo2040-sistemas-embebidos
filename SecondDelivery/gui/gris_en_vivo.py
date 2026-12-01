"""Localización con el degradado de gris, en vivo: lo que dicen los sensores contra la cámara.

Uso (desde SecondDelivery/, conectado al WiFi del laboratorio; el Zumo con ZumoGrayLevel y
conectado por USB a la laptop, con el monitor serial de VS Code CERRADO; la Pico 2 W con
PicoLPBridge para la pose de la cámara):
    pip install pyserial          (una sola vez)
    python gui/gris_en_vivo.py --puerto COM6

La GUI también le pasa al Zumo la pose de la cámara por el USB (líneas "P x y ang"), así que
para medir el ángulo no hace falta que la Pico le llegue por CAN.

El degradado es radial: el gris solo depende de la distancia r a la esquina blanca. La GUI
abre el serial del Zumo y le manda "v": el Zumo imprime cada 200 ms la línea D con el radio
que dan sus sensores con la tabla de calibración. El botón "Medir ángulo" manda "l": el Zumo
se mueve ~10 cm para medir el gradiente y regresa; de su línea L sale β = hacia dónde queda la
esquina blanca respecto al frente del Zumo (0 = enfrente, + = a la izquierda). Al cerrar
manda "q".

El mapa muestra:
  - el degradado (esquina blanca = (0,0), oscura = (1,1)) y al Zumo según la cámara;
  - solo si la cámara lo ve dentro del degradado: el arco de radio r que dicen los sensores
    (el Zumo está en algún punto de ese arco) y, si ya se midió β, el punto que sale de juntar
    r y β con el rumbo de la cámara (rombo morado).
Usa la biblioteca estándar de Python (tkinter incluido) y pyserial.
"""
import argparse
import math
import queue
import socket
import threading
import time
import tkinter as tk

import serial

from elegir_waypoint import (BG, CAMERA_PORT, FONT, GREEN, GREEN_DARK, MUTED, PANEL,
                             POSE_TIMEOUT_S, SUBSCRIBE_PORT, TEXT, YELLOW, parse_pose, wrap_pi)

# Esquinas del degradado en coordenadas de la cámara (comandos w y k de ZumoGrayLevel).
WHITE = (0.592, -1.209)
DARK = (-0.390, -0.072)
SENSOR_AHEAD = 0.055     # m, del centro del marcador a la fila de sensores
GRAY_TIMEOUT_S = 1.0
SIZE = 560               # pixeles del mapa
MARGIN = 40
CELLS = 24               # cuadros por lado para pintar el degradado
SENS = "#8e44ad"


class App:
    def __init__(self, root, port, server_ip, white, dark):
        self.root = root
        self.events = queue.Queue()
        self.pose, self.pose_time = None, 0.0
        self.gray, self.gray_time = None, 0.0     # (r_m o None, suma_us, en_tabla)
        self.beta, self.beta_time = None, 0.0     # rad, último β medido con "l"
        self.white, self.dark = white, dark
        self.cam_packets, self.cam_error = 0, ""   # diagnóstico si no llega la pose
        wx, wy = white
        dx, dy = dark[0] - wx, dark[1] - wy
        self.side = math.hypot(dx, dy) / math.sqrt(2)
        # Ejes del degradado: u y v van por los lados que salen de la esquina blanca (±45°
        # de la diagonal), con largo 1 = un lado.
        rot = lambda a: (math.cos(a) * dx - math.sin(a) * dy, math.sin(a) * dx + math.cos(a) * dy)
        self.eu = tuple(c / math.sqrt(2) for c in rot(-math.pi / 4))
        self.ev = tuple(c / math.sqrt(2) for c in rot(math.pi / 4))
        corners = [white, dark, (wx + self.eu[0], wy + self.eu[1]), (wx + self.ev[0], wy + self.ev[1])]
        xs, ys = [c[0] for c in corners], [c[1] for c in corners]
        self.x0, self.y1 = min(xs), max(ys)
        self.scale = (SIZE - 2 * MARGIN) / max(max(xs) - self.x0, self.y1 - min(ys))

        root.title("AgroZumo: posición con el gris")
        root.configure(bg=BG)
        bar = tk.Frame(root, bg=GREEN)
        bar.grid(row=0, column=0, columnspan=2, sticky="ew")
        tk.Label(bar, text="Posición con el degradado de gris", bg=GREEN, fg="white",
                 font=(FONT, 16, "bold")).pack(side="left", padx=12, pady=8)
        self.canvas = tk.Canvas(root, width=SIZE, height=SIZE, bg=PANEL, highlightthickness=0)
        self.canvas.grid(row=1, column=0, padx=14, pady=14)
        panel = tk.Frame(root, bg=PANEL, padx=14, pady=12)
        panel.grid(row=1, column=1, sticky="n", padx=(0, 14), pady=14)
        self.where = tk.Label(panel, text="Esperando la cámara…", bg=PANEL, fg=TEXT, width=34,
                              anchor="w", justify="left", font=(FONT, 12, "bold"))
        self.where.pack(anchor="w")
        self.info = tk.Label(panel, text="", bg=PANEL, fg=TEXT, anchor="w", justify="left",
                             font=("Consolas", 10))
        self.info.pack(anchor="w", pady=(8, 0))
        tk.Button(panel, text="Medir ángulo (el Zumo avanza ~10 cm y regresa)", bg=GREEN, fg="white",
                  activebackground=GREEN_DARK, activeforeground="white", relief="flat",
                  font=(FONT, 10, "bold"), command=self.measure_beta).pack(fill="x", pady=(12, 0), ipady=4)
        tk.Label(panel, text="Amarillo = cámara (punto = sensores)\nMorado = lo que dicen los sensores",
                 bg=PANEL, fg=MUTED, justify="left", font=(FONT, 9)).pack(anchor="w", pady=(12, 0))
        self.draw_gradient()

        self.serial_error, self.zumo_last = "", ""
        try:
            # write_timeout=0: si el Zumo está ocupado y su buffer se llena, se descarta la pose
            # en vez de congelar la ventana.
            self.ser = serial.Serial(port, 115200, timeout=0.5, write_timeout=0)
        except serial.SerialException as e:
            self.ser, self.serial_error = None, f"no se pudo abrir {port}: {e}\n(¿monitor serial de VS Code abierto?)"
        if self.ser:
            threading.Thread(target=self.rx_zumo, daemon=True).start()
            self.send("v")
        threading.Thread(target=self.rx_camera, args=(server_ip,), daemon=True).start()
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(50, self.update)

    def px(self, x, y):
        return MARGIN + (x - self.x0) * self.scale, MARGIN + (self.y1 - y) * self.scale

    def world(self, u, v):
        return (self.white[0] + u * self.eu[0] + v * self.ev[0],
                self.white[1] + u * self.eu[1] + v * self.ev[1])

    def uv(self, x, y):
        """Coordenadas normalizadas (blanca = (0,0), oscura = (1,1))."""
        dx, dy = x - self.white[0], y - self.white[1]
        return ((dx * self.eu[0] + dy * self.eu[1]) / self.side ** 2,
                (dx * self.ev[0] + dy * self.ev[1]) / self.side ** 2)

    def draw_gradient(self):
        c = self.canvas
        for i in range(CELLS):
            for j in range(CELLS):
                u, v = (i + 0.5) / CELLS, (j + 0.5) / CELLS
                g = int(245 - 200 * min(1.0, math.hypot(u, v) / math.sqrt(2)))
                pts = [self.px(*self.world(a / CELLS, b / CELLS))
                       for a, b in ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1))]
                c.create_polygon(*[v for p in pts for v in p], fill=f"#{g:02x}{g:02x}{g:02x}", outline="")
        for (x, y), name in ((self.white, "(0,0) blanca"), (self.dark, "(1,1) oscura")):
            px, py = self.px(x, y)
            c.create_oval(px - 5, py - 5, px + 5, py + 5, fill=GREEN_DARK, outline="")
            c.create_text(px, py - 14, text=name, fill=GREEN_DARK, font=(FONT, 9, "bold"))

    def send(self, cmd):
        if self.ser:
            try:
                self.ser.write((cmd + "\n").encode())
            except serial.SerialTimeoutException:
                pass
            except serial.SerialException as e:
                self.serial_error = str(e)

    def measure_beta(self):
        self.zumo_last = "midiendo el ángulo..."
        self.send("l")

    def close(self):
        self.send("q")
        self.root.destroy()

    def rx_zumo(self):
        """Líneas del Zumo: D,r_m,suma_us,en_tabla (en vivo) y L,... (comando l)."""
        while True:
            try:
                line = self.ser.readline().decode(errors="replace").strip()
            except serial.SerialException as e:
                self.serial_error = str(e)
                return
            parts = line.split(",")
            try:
                if parts[0] == "D" and len(parts) == 4:
                    self.events.put(("gris", (float(parts[1]), float(parts[2]), parts[3] == "1")))
                elif parts[0] == "L" and len(parts) == 8:
                    self.events.put(("beta", math.radians(float(parts[4]))))
                elif line and not line.startswith(("D,", "G,")):
                    self.zumo_last = line
            except ValueError:
                pass

    def rx_camera(self, server_ip):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("", CAMERA_PORT))
        except OSError as e:
            self.cam_error = f"no se pudo abrir el puerto {CAMERA_PORT}: {e}"
            return
        sock.settimeout(0.5)
        next_sub = 0.0
        while True:
            if time.monotonic() >= next_sub:
                next_sub = time.monotonic() + 2.0
                try:
                    sock.sendto(b"subscribe", (server_ip, SUBSCRIBE_PORT))
                except OSError:
                    pass
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            self.cam_packets += 1
            pose = parse_pose(data)
            if pose:
                self.events.put(("pose", pose))

    def update(self):
        now = time.monotonic()
        while not self.events.empty():
            kind, value = self.events.get()
            if kind == "pose":
                self.pose, self.pose_time = value, now
                # La misma pose al Zumo por el USB: para "l" no depende del CAN ni de la Pico.
                self.send("P {:.3f} {:.3f} {:.1f}".format(*value))
            elif kind == "beta":
                self.beta, self.beta_time = value, now
            else:
                r, s_us, in_range = value
                self.gray, self.gray_time = (None if r < 0 else r, round(s_us), in_range), now
        self.draw(now)
        self.root.after(50, self.update)

    def draw(self, now):
        c = self.canvas
        c.delete("vivo")
        if not self.pose or now - self.pose_time > POSE_TIMEOUT_S:
            self.where.configure(text="Sin pose de la cámara", fg=TEXT)
            self.info.configure(text=self.cam_error or
                                f"paquetes de la cámara: {self.cam_packets}\n"
                                + ("(llegan, pero sin el marcador 4)" if self.cam_packets
                                   else "(no llega nada: WiFi del lab, firewall\no la otra GUI abierta)"))
            return
        x, y, ang = self.pose
        th = math.radians(ang)
        sx, sy = x + SENSOR_AHEAD * math.cos(th), y + SENSOR_AHEAD * math.sin(th)
        u, v = self.uv(sx, sy)
        inside = 0 <= u <= 1 and 0 <= v <= 1
        wx, wy = self.white
        r_cam = math.hypot(sx - wx, sy - wy)
        b_cam = wrap_pi(math.atan2(wy - sy, wx - sx) - th)
        lines = [f"cámara    u={u:.2f} v={v:.2f}", f"cámara    r={r_cam:.3f} m  β={math.degrees(b_cam):+5.0f}°"]
        fresh = self.gray and now - self.gray_time <= GRAY_TIMEOUT_S
        if not inside:
            self.where.configure(text="Fuera del degradado", fg=MUTED)
        elif not fresh:
            self.where.configure(text="Dentro del degradado\n(no llegan datos de los sensores)", fg=TEXT)
        else:
            self.where.configure(text="Dentro del degradado", fg=GREEN_DARK)
            r_s, s_us, in_range = self.gray
            lines.append(f"suma de los 5 sensores: {s_us} µs")
            if r_s is None:
                lines.append("sensores: sin piso")
            else:
                lines.append(f"sensores  r={r_s:.3f} m  error {1000 * (r_s - r_cam):+.0f} mm"
                             + ("" if in_range else "\n          (fuera de la tabla)"))
                self.draw_arc(r_s)
            if self.beta is not None:
                lines.append(f"sensores  β={math.degrees(self.beta):+5.0f}°  error "
                             f"{math.degrees(wrap_pi(self.beta - b_cam)):+.0f}°  (hace {now - self.beta_time:.0f} s)")
                if r_s is not None:
                    # Con r y β, más el rumbo de la cámara, sale un punto: la esquina blanca
                    # está a r en la dirección θ + β.
                    ex, ey = wx - r_s * math.cos(th + self.beta), wy - r_s * math.sin(th + self.beta)
                    lines.append(f"punto (r, β, rumbo): error {100 * math.hypot(ex - sx, ey - sy):.1f} cm")
                    px, py = self.px(ex, ey)
                    c.create_polygon(px, py - 9, px + 9, py, px, py + 9, px - 9, py, fill=SENS,
                                     outline="white", tags="vivo")
        if self.serial_error:
            lines.append("\n" + self.serial_error)
        if self.zumo_last:
            lines.append(f"\nZumo: {self.zumo_last[:44]}")
        self.info.configure(text="\n".join(lines))
        px, py = self.px(x, y)
        spx, spy = self.px(sx, sy)
        c.create_oval(px - 10, py - 10, px + 10, py + 10, fill=YELLOW, outline=GREEN_DARK, width=2, tags="vivo")
        c.create_line(px, py, px + 26 * math.cos(th), py - 26 * math.sin(th), arrow="last",
                      fill=GREEN_DARK, width=3, tags="vivo")
        c.create_oval(spx - 3, spy - 3, spx + 3, spy + 3, fill=GREEN_DARK, outline="", tags="vivo")

    def draw_arc(self, r):
        """Arco de radio r alrededor de la esquina blanca, solo dentro del degradado."""
        wx, wy = self.white
        start = math.degrees(math.atan2(self.eu[1], self.eu[0]))
        extent = math.degrees(wrap_pi(math.atan2(self.ev[1], self.ev[0]) - math.radians(start)))
        cx, cy = self.px(wx, wy)
        k = r * self.scale
        self.canvas.create_arc(cx - k, cy - k, cx + k, cy + k, start=start, extent=extent,
                               style="arc", outline=SENS, width=4, tags="vivo")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--puerto", default="COM6", help="puerto serial del Zumo (el del monitor de VS Code)")
    ap.add_argument("--servidor", default="192.168.12.1", help="IP del servidor de la cámara")
    ap.add_argument("--blanca", nargs=2, type=float, default=WHITE, metavar=("X", "Y"))
    ap.add_argument("--oscura", nargs=2, type=float, default=DARK, metavar=("X", "Y"))
    args = ap.parse_args()
    root = tk.Tk()
    App(root, args.puerto, args.servidor, tuple(args.blanca), tuple(args.oscura))
    root.mainloop()


if __name__ == "__main__":
    main()
