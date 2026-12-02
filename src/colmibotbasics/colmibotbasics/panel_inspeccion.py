"""Panel de operador del Colmibot (Tkinter).

Muestra:
  - Modo AUTO / MANUAL (de mode_manager), paro de emergencia y obstaculo enfrente.
  - Estado de la ruta y de la inspeccion.
  - Cajas contadas en cada punto de control (ultima foto de cada uno) y el total.

Botones (servicios de mode_manager, en lugar de botones del control PS):
  - Volver a AUTO      -> /colmibot/resume_auto (doble llave: tambien exige ToF libres)
  - Pasar a MANUAL     -> /colmibot/request_manual
  - Paro de emergencia -> /colmibot/estop (otro clic lo libera; queda en MANUAL)

Uso:
  ros2 run colmibotbasics panel_inspeccion
Necesita python3-tk (sudo apt install python3-tk).
"""
import json
import signal
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

VERDE, ROJO, NARANJA, GRIS = '#40916C', '#D65A65', '#E9A23B', '#94A3B8'


class PanelNode(Node):
    """Parte ROS: guarda el estado; la ventana lo lee cada 100 ms."""

    def __init__(self):
        super().__init__('panel_inspeccion')
        # Puntos de control en el orden de la ruta (ID del ArUco)
        self.puntos = list(self.declare_parameter('puntos', [1, 0]).value)

        self.modo = None
        self.modo_desde = None
        self.estop = False
        self.obstaculo = False
        self.ruta_estado = '—'
        self.inspeccion_estado = '—'
        self.conteos = {}           # marker_id -> (cajas, hora, foto)
        self.mensaje = ''
        self.cambio_a_manual = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/mode', self.on_mode, latched)
        self.create_subscription(Bool, '/estop_active', self.on_estop, latched)
        self.create_subscription(String, '/ruta/estado', self.on_ruta, latched)
        self.create_subscription(Bool, '/safety/obstacle', self.on_obstaculo, 10)
        self.create_subscription(String, '/alinear_aruco/estado', self.on_inspeccion, 10)
        self.create_subscription(String, '/inspeccion/resultado', self.on_resultado, 10)

        self.resume_cli = self.create_client(Trigger, '/colmibot/resume_auto')
        self.manual_cli = self.create_client(Trigger, '/colmibot/request_manual')
        self.estop_cli = self.create_client(SetBool, '/colmibot/estop')

    # ---------- suscripciones ----------
    def on_mode(self, msg):
        if msg.data != self.modo:
            if msg.data == 'MANUAL' and self.modo is not None:
                self.cambio_a_manual = True     # la ventana avisa (sonido)
            self.modo = msg.data
            self.modo_desde = time.strftime('%H:%M:%S')

    def on_estop(self, msg):
        self.estop = msg.data

    def on_obstaculo(self, msg):
        self.obstaculo = msg.data

    def on_ruta(self, msg):
        self.ruta_estado = msg.data

    def on_inspeccion(self, msg):
        self.inspeccion_estado = msg.data

    def on_resultado(self, msg):
        try:
            r = json.loads(msg.data)
            mid = int(r['marker_id'])
            self.conteos[mid] = (int(r['cajas']), time.strftime('%H:%M:%S'), r.get('foto', ''))
            if mid not in self.puntos:
                self.puntos.append(mid)
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warn(f'Resultado no valido: {msg.data} ({exc})')

    # ---------- botones -> servicios ----------
    def llamar(self, cliente, req, nombre):
        if not cliente.service_is_ready():
            self.mensaje = f'{nombre}: servicio no disponible (¿corre mode_manager?)'
            return
        self.mensaje = f'{nombre}: enviando...'
        cliente.call_async(req).add_done_callback(lambda f: self.respuesta(nombre, f))

    def respuesta(self, nombre, future):
        res = future.result()
        if res is None:
            self.mensaje = f'{nombre}: sin respuesta'
        else:
            self.mensaje = f'{nombre}: {res.message}' if res.success else \
                f'{nombre} rechazado: {res.message}'
        self.get_logger().info(self.mensaje)

    def volver_auto(self):
        self.llamar(self.resume_cli, Trigger.Request(), 'Volver a AUTO')

    def pasar_manual(self):
        self.llamar(self.manual_cli, Trigger.Request(), 'Pasar a MANUAL')

    def paro(self):
        req = SetBool.Request()
        req.data = not self.estop
        self.llamar(self.estop_cli, req, 'Paro de emergencia' if req.data else 'Liberar paro')


class Panel:
    """Parte grafica."""

    def __init__(self, root, node):
        self.root, self.node = root, node
        root.title('Colmibot - panel de inspección')
        root.geometry('520x560')
        root.minsize(420, 480)
        pad = {'padx': 12, 'pady': 6}

        # Modo
        self.modo_lbl = tk.Label(root, text='SIN DATOS', font=('Helvetica', 32, 'bold'),
                                 fg='white', bg=GRIS, pady=10)
        self.modo_lbl.pack(fill='x', **pad)
        self.alertas_lbl = tk.Label(root, text='', font=('Helvetica', 12, 'bold'), fg=ROJO)
        self.alertas_lbl.pack(fill='x')

        # Botones
        botones = tk.Frame(root)
        botones.pack(fill='x', **pad)
        for col in range(3):
            botones.columnconfigure(col, weight=1)
        tk.Button(botones, text='Volver a AUTO', bg=VERDE, fg='white', height=2,
                  command=node.volver_auto).grid(row=0, column=0, sticky='ew', padx=3)
        tk.Button(botones, text='Pasar a MANUAL', bg=NARANJA, fg='white', height=2,
                  command=node.pasar_manual).grid(row=0, column=1, sticky='ew', padx=3)
        self.paro_btn = tk.Button(botones, text='PARO', bg=ROJO, fg='white', height=2,
                                  command=node.paro)
        self.paro_btn.grid(row=0, column=2, sticky='ew', padx=3)
        self.msg_lbl = tk.Label(root, text='', fg=GRIS, wraplength=480, justify='left')
        self.msg_lbl.pack(fill='x', padx=12)

        # Estado de ruta e inspeccion
        estado = tk.Frame(root)
        estado.pack(fill='x', **pad)
        self.ruta_lbl = tk.Label(estado, text='', anchor='w')
        self.ruta_lbl.pack(fill='x')
        self.insp_lbl = tk.Label(estado, text='', anchor='w')
        self.insp_lbl.pack(fill='x')

        # Conteo de cajas
        tk.Label(root, text='Cajas por punto de control', font=('Helvetica', 12, 'bold'),
                 anchor='w').pack(fill='x', padx=12, pady=(10, 0))
        self.tabla = ttk.Treeview(root, columns=('cajas', 'hora'), show='tree headings', height=5)
        self.tabla.heading('#0', text='Punto')
        self.tabla.heading('cajas', text='Cajas')
        self.tabla.heading('hora', text='Última foto')
        self.tabla.column('#0', width=200)
        self.tabla.column('cajas', width=80, anchor='center')
        self.tabla.column('hora', width=120, anchor='center')
        self.tabla.pack(fill='both', expand=True, padx=12)
        self.total_lbl = tk.Label(root, text='', font=('Helvetica', 20, 'bold'))
        self.total_lbl.pack(**pad)

        self.refrescar()

    def refrescar(self):
        n = self.node
        # Modo
        if n.modo == 'AUTO':
            self.modo_lbl.config(text='AUTO', bg=VERDE)
        elif n.modo == 'MANUAL':
            self.modo_lbl.config(text=f'MANUAL  (desde {n.modo_desde})', bg=NARANJA)
        else:
            self.modo_lbl.config(text='SIN DATOS (¿corre mode_manager?)', bg=GRIS)
        if n.cambio_a_manual:
            n.cambio_a_manual = False
            self.root.bell()
        alertas = []
        if n.estop:
            alertas.append('PARO DE EMERGENCIA ACTIVO')
        if n.obstaculo:
            alertas.append('Obstáculo enfrente')
        self.alertas_lbl.config(text='   ·   '.join(alertas))
        self.paro_btn.config(text='Liberar paro' if n.estop else 'PARO')
        self.msg_lbl.config(text=n.mensaje)

        # Estados
        self.ruta_lbl.config(text=f'Ruta: {n.ruta_estado}')
        self.insp_lbl.config(text=f'Inspección: {n.inspeccion_estado}')

        # Tabla y total
        self.tabla.delete(*self.tabla.get_children())
        total = 0
        for mid in n.puntos:
            if mid in n.conteos:
                cajas, hora, _ = n.conteos[mid]
                total += cajas
                self.tabla.insert('', 'end', text=f'ArUco {mid}', values=(cajas, hora))
            else:
                self.tabla.insert('', 'end', text=f'ArUco {mid}', values=('—', 'pendiente'))
        hechos = len([m for m in n.puntos if m in n.conteos])
        self.total_lbl.config(text=f'Total: {total} cajas  ({hechos}/{len(n.puntos)} puntos)')

        self.root.after(100, self.refrescar)


def main(args=None):
    rclpy.init(args=args)
    node = PanelNode()
    root = tk.Tk()
    Panel(root, node)

    def girar_ros():
        for _ in range(20):     # atender los mensajes pendientes sin bloquear la ventana
            rclpy.spin_once(node, timeout_sec=0.0)
        root.after(20, girar_ros)

    root.after(20, girar_ros)
    signal.signal(signal.SIGINT, lambda *_: root.quit())   # Ctrl+C / ros2 launch
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
