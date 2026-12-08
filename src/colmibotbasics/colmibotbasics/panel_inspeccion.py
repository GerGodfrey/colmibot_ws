"""Panel de operador del Colmibot (Tkinter).

Muestra:
  - Modo AUTO / MANUAL (de mode_manager), paro de emergencia y obstaculo enfrente.
  - Estado de la ruta y de la inspeccion.
  - Cajas contadas en cada punto de control (ultima foto de cada uno) y el total.
  - Obstrucciones: objetos no contemplados que frenaron al robot en su ruta.
    Cuenta una cuando /safety/obstacle se activa en AUTO con la ruta avanzando
    o girando (no durante la inspeccion, donde el robot se acerca a las cajas
    a proposito). Si se vuelve a activar menos de `obstruccion_union` s despues
    de despejarse, es la misma obstruccion (una persona que se mueve, el umbral).

Botones (servicios de mode_manager, en lugar de botones del control PS):
  - Volver a AUTO      -> /colmibot/resume_auto (doble llave: tambien exige ToF libres)
  - Pasar a MANUAL     -> /colmibot/request_manual
  - Paro de emergencia -> /colmibot/estop (otro clic lo libera; queda en MANUAL)

Manejo manual (en lugar del control PS, que no llega a la Pi):
  Flechas en pantalla o teclas (flechas / WASD) -> /cmd_vel_teleop a 20 Hz.
  Hay que MANTENERLAS presionadas, como la X del control: al soltar, el robot
  para. mode_manager solo las obedece en MANUAL, y safety_stop sigue frenando
  ante obstaculos. Si el panel se cierra o se cuelga, mode_manager frena solo
  (source_timeout 0.3 s).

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
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

VERDE, ROJO, NARANJA, GRIS = '#40916C', '#D65A65', '#E9A23B', '#94A3B8'


class PanelNode(Node):
    """Parte ROS: guarda el estado; la ventana lo lee cada 100 ms."""

    def __init__(self):
        super().__init__('panel_inspeccion')
        # Puntos de control en el orden de la ruta (ID del ArUco)
        self.puntos = list(self.declare_parameter('puntos', [1, 0]).value)
        self.obstruccion_union = float(self.declare_parameter('obstruccion_union', 2.0).value)
        # Manejo manual: velocidades maximas (mode_manager recorta a 0.2 / 0.5)
        self.max_lineal = float(self.declare_parameter('max_lineal', 0.15).value)
        self.max_angular = float(self.declare_parameter('max_angular', 0.5).value)
        self.manejo = (0.0, 0.0)    # (adelante -1..1, giro izquierda -1..1)
        self.manejando = False      # True mientras publica en /cmd_vel_teleop
        self.escala = 1.0           # 0..1, del deslizador de velocidad

        self.modo = None
        self.modo_desde = None
        self.estop = False
        self.obstaculo = False
        self.ruta_estado = '—'
        self.inspeccion_estado = '—'
        self.conteos = {}           # marker_id -> (cajas, hora, foto)
        self.mensaje = ''
        self.cambio_a_manual = False
        # Obstrucciones: dicts con inicio/fin (time.monotonic), hora, tramo, manual
        self.obstrucciones = []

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

        self.teleop_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.create_timer(0.05, self.publicar_manejo)     # 20 Hz

    # ---------- manejo manual ----------
    def publicar_manejo(self):
        """Publica mientras haya una direccion presionada; al soltar, un solo cero
        (como colmibot_controller), para no tapar a otras fuentes de teleop."""
        adelante, giro = self.manejo
        if adelante or giro:
            cmd = Twist()
            cmd.linear.x = adelante * self.max_lineal * self.escala
            cmd.angular.z = giro * self.max_angular * self.escala
            self.teleop_pub.publish(cmd)
            self.manejando = True
        elif self.manejando:
            self.teleop_pub.publish(Twist())
            self.manejando = False

    # ---------- suscripciones ----------
    def on_mode(self, msg):
        if msg.data != self.modo:
            if msg.data == 'MANUAL' and self.modo is not None:
                self.cambio_a_manual = True     # la ventana avisa (sonido)
                ultima = self.obstruccion_vigente()
                if ultima is not None:
                    ultima['manual'] = True     # el obstaculo lo mando a MANUAL
            self.modo = msg.data
            self.modo_desde = time.strftime('%H:%M:%S')

    def on_estop(self, msg):
        self.estop = msg.data

    def on_obstaculo(self, msg):
        ahora = time.monotonic()
        if msg.data and not self.obstaculo:          # se activo
            ultima = self.obstruccion_vigente()
            if ultima is not None:
                ultima['fin'] = None                 # la misma obstruccion sigue
            elif self.en_ruta():
                tramo = self.ruta_estado.split('wp=')[-1] if 'wp=' in self.ruta_estado else '?'
                self.obstrucciones.append({'inicio': ahora, 'fin': None, 'manual': False,
                                           'hora': time.strftime('%H:%M:%S'), 'tramo': tramo})
                self.get_logger().warn(
                    f'Obstruccion #{len(self.obstrucciones)} en la ruta (hacia wp {tramo})')
        elif not msg.data and self.obstaculo:        # se despejo
            ultima = self.obstruccion_vigente()
            if ultima is not None and ultima['fin'] is None:
                ultima['fin'] = ahora
        self.obstaculo = msg.data

    def en_ruta(self):
        """AUTO y la ruta moviendose (no en inspeccion, tarea ni fin)."""
        estado = self.ruta_estado.split()[0] if self.ruta_estado.split() else ''
        return self.modo == 'AUTO' and estado in ('GIRAR', 'PAUSA', 'AVANZAR', 'GIRAR_A_OBJETIVO')

    def obstruccion_vigente(self):
        """La ultima obstruccion si sigue activa o se despejo hace poco."""
        if not self.obstrucciones:
            return None
        ultima = self.obstrucciones[-1]
        if ultima['fin'] is None or time.monotonic() - ultima['fin'] < self.obstruccion_union:
            return ultima
        return None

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
        root.geometry('540x960')
        root.minsize(440, 760)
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

        self.crear_manejo(pad)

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
        self.tabla = ttk.Treeview(root, columns=('cajas', 'hora'), show='tree headings', height=3)
        self.tabla.heading('#0', text='Punto')
        self.tabla.heading('cajas', text='Cajas')
        self.tabla.heading('hora', text='Última foto')
        self.tabla.column('#0', width=200)
        self.tabla.column('cajas', width=80, anchor='center')
        self.tabla.column('hora', width=120, anchor='center')
        self.tabla.pack(fill='both', expand=True, padx=12)
        self.total_lbl = tk.Label(root, text='', font=('Helvetica', 20, 'bold'))
        self.total_lbl.pack(**pad)

        # Obstrucciones en la ruta
        self.obst_titulo = tk.Label(root, text='', font=('Helvetica', 12, 'bold'), anchor='w')
        self.obst_titulo.pack(fill='x', padx=12, pady=(4, 0))
        self.obst_tabla = ttk.Treeview(root, columns=('hora', 'tramo', 'duracion', 'resultado'),
                                       show='headings', height=3)
        for col, texto, ancho in (('hora', 'Hora', 90), ('tramo', 'Hacia wp', 80),
                                  ('duracion', 'Bloqueado', 90), ('resultado', 'Resultado', 170)):
            self.obst_tabla.heading(col, text=texto)
            self.obst_tabla.column(col, width=ancho, anchor='center')
        self.obst_tabla.pack(fill='both', expand=True, padx=12, pady=(0, 10))

        self.refrescar()

    # ---------- manejo manual ----------
    # direccion -> (adelante, giro izquierda)
    DIRECCIONES = {'adelante': (1, 0), 'atras': (-1, 0), 'izquierda': (0, 1), 'derecha': (0, -1),
                   'adelante_izq': (1, 1), 'adelante_der': (1, -1)}
    TECLAS = {'Up': 'adelante', 'w': 'adelante', 'Down': 'atras', 's': 'atras',
              'Left': 'izquierda', 'a': 'izquierda', 'Right': 'derecha', 'd': 'derecha'}

    def crear_manejo(self, pad):
        marco = tk.LabelFrame(self.root, text='Manejo manual (mantener presionado; solo en MANUAL)',
                              padx=8, pady=6)
        marco.pack(fill='x', **pad)
        flechas = tk.Frame(marco)
        flechas.pack(side='left')
        self.presionados = set()      # direcciones presionadas (botones y teclas)
        self.soltado_en = {}          # tecla -> momento en que se solto
        for texto, direccion, fila, col in (('↖', 'adelante_izq', 0, 0), ('▲', 'adelante', 0, 1),
                                            ('↗', 'adelante_der', 0, 2), ('◀', 'izquierda', 1, 0),
                                            ('▼', 'atras', 1, 1), ('▶', 'derecha', 1, 2)):
            b = tk.Button(flechas, text=texto, width=4, height=2, font=('Helvetica', 16, 'bold'))
            b.grid(row=fila, column=col, padx=2, pady=2)
            b.bind('<ButtonPress-1>', lambda _e, d=direccion: self.presionar(d))
            b.bind('<ButtonRelease-1>', lambda _e, d=direccion: self.soltar(d))
            b.bind('<Leave>', lambda _e, d=direccion: self.soltar(d))   # salio del boton

        derecha = tk.Frame(marco)
        derecha.pack(side='left', fill='both', expand=True, padx=(12, 0))
        tk.Label(derecha, text='Velocidad (%)', anchor='w').pack(fill='x')
        self.vel = tk.Scale(derecha, from_=20, to=100, orient='horizontal', resolution=10,
                            command=lambda v: setattr(self.node, 'escala', float(v) / 100.0))
        self.vel.set(60)
        self.node.escala = 0.6
        self.vel.pack(fill='x')
        tk.Label(derecha, text='Teclas: flechas o W A S D', fg=GRIS, anchor='w').pack(fill='x')
        self.manejo_lbl = tk.Label(derecha, text='', anchor='w', font=('Helvetica', 11, 'bold'))
        self.manejo_lbl.pack(fill='x', pady=(4, 0))

        self.root.bind('<KeyPress>', self.tecla_presionada)
        self.root.bind('<KeyRelease>', self.tecla_soltada)
        self.root.bind('<FocusOut>', lambda _e: self.soltar_todo())   # cambio de ventana

    def presionar(self, direccion):
        self.presionados.add(direccion)
        self.actualizar_manejo()

    def soltar(self, direccion):
        self.presionados.discard(direccion)
        self.actualizar_manejo()

    def soltar_todo(self):
        self.presionados.clear()
        self.actualizar_manejo()

    def tecla_presionada(self, evento):
        direccion = self.TECLAS.get(evento.keysym if len(evento.keysym) > 1 else evento.keysym.lower())
        if direccion:
            self.soltado_en.pop(evento.keysym, None)
            self.presionar(direccion)

    def tecla_soltada(self, evento):
        direccion = self.TECLAS.get(evento.keysym if len(evento.keysym) > 1 else evento.keysym.lower())
        if not direccion:
            return
        # Al mantener una tecla, el sistema manda soltar+presionar repetidos:
        # solo se suelta si no vuelve a presionarse en 80 ms
        marca = time.monotonic()
        self.soltado_en[evento.keysym] = marca

        def confirmar():
            if self.soltado_en.get(evento.keysym) == marca:
                del self.soltado_en[evento.keysym]
                self.soltar(direccion)
        self.root.after(80, confirmar)

    def actualizar_manejo(self):
        adelante = max(-1, min(1, sum(self.DIRECCIONES[d][0] for d in self.presionados)))
        giro = max(-1, min(1, sum(self.DIRECCIONES[d][1] for d in self.presionados)))
        self.node.manejo = (float(adelante), float(giro))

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
        if n.manejo != (0.0, 0.0):
            if n.modo == 'MANUAL' and not n.estop:
                self.manejo_lbl.config(text='Moviendo', fg=VERDE)
            else:
                self.manejo_lbl.config(text='No se mueve: pasa a MANUAL' if not n.estop
                                       else 'No se mueve: paro activo', fg=ROJO)
        else:
            self.manejo_lbl.config(text='Detenido', fg=GRIS)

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

        # Obstrucciones (la mas reciente arriba)
        self.obst_titulo.config(text=f'Obstrucciones en la ruta: {len(n.obstrucciones)}')
        self.obst_tabla.delete(*self.obst_tabla.get_children())
        ahora = time.monotonic()
        for ev in reversed(n.obstrucciones):
            dur = (ev['fin'] if ev['fin'] is not None else ahora) - ev['inicio']
            if ev['fin'] is None:
                resultado = 'MANUAL, sigue bloqueado' if ev['manual'] else 'bloqueado'
            else:
                resultado = 'resuelto en MANUAL' if ev['manual'] else 'se despejó solo'
            self.obst_tabla.insert('', 'end', values=(ev['hora'], ev['tramo'], f'{dur:.0f} s', resultado))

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
