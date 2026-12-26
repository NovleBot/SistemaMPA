#  /$$      /$$ /$$$$$$$   /$$$$$$           /$$$$$$  /$$     /$$ /$$$$$$  /$$$$$$$$ /$$$$$$$$ /$$      /$$| #
# | $$$    /$$$| $$__  $$ /$$__  $$         /$$__  $$|  $$   /$$//$$__  $$|__  $$__/| $$_____/| $$$    /$$$| #
# | $$$$  /$$$$| $$  \ $$| $$  \ $$        | $$  \__/ \  $$ /$$/| $$  \__/   | $$   | $$      | $$$$  /$$$$| #
# | $$ $$/$$ $$| $$$$$$$/| $$$$$$$$ /$$$$$$|  $$$$$$   \  $$$$/ |  $$$$$$    | $$   | $$$$$   | $$ $$/$$ $$| #
# | $$  $$$| $$| $$____/ | $$__  $$|______/ \____  $$   \  $$/   \____  $$   | $$   | $$__/   | $$  $$$| $$| #
# | $$\  $ | $$| $$      | $$  | $$         /$$  \ $$    | $$    /$$  \ $$   | $$   | $$      | $$\  $ | $$| #
# | $$ \/  | $$| $$      | $$  | $$        |  $$$$$$/    | $$   |  $$$$$$/   | $$   | $$$$$$$$| $$ \/  | $$| #
# |__/     |__/|__/      |__/  |__/         \______/     |__/    \______/    |__/   |________/|__/     |__/| #
                                                                                                         

from machine import I2C, Pin, ADC
from imu import MPU6050
import time, socket, network
import json, math, gc

gc.enable()

# ==============================================================================
# 1. CONFIGURACIÓN DE RED Y CREDENCIALES
# ==============================================================================
SSID 		= 'COY2.4'
PASSWORD 	= 'Casanuevo1'
WEB_USER 	= 'machine01'
WEB_PASS 	= 'mch01'

# ==============================================================================
# 2. HARDWARE Y SENSORES
# ==============================================================================
i2c = I2C(0, scl=Pin(5), sda=Pin(4), freq=50000)
imu = MPU6050(i2c)

adc_sound = ADC(Pin(26))
adc_current = ADC(Pin(27))
adc_voltage = ADC(Pin(28))

pin_encoder = Pin(15, Pin.IN, Pin.PULL_UP)
pulsos_encoder = 0
PULSOS_POR_VUELTA = 20

def contar_pulso(pin):
    global pulsos_encoder
    pulsos_encoder += 1

pin_encoder.irq(trigger=Pin.IRQ_RISING, handler=contar_pulso)

# ==============================================================================
# 3. ESTADO E HISTORIAL COMPACTO EN RAM
# ==============================================================================
estado = {
    "activo": True, "ax": 0.0, "ay": 0.0, "az": 0.0, "v_rms": 0.0,
    "temp": 0.0, "ruido": 0.0, "rpm": 0.0, "corriente": 0.0, "voltaje": 0.0,
    "horas_trabajo": 0.0, "autonomia_est": 100.0, "zona_iso": "A",
    "condicion_iso": "BUENO", "alertas": []
}

LIMITES = {"v_rms_max": 2.8, "temp_max": 75.0, "ruido_max": 85.0, "corr_max": 15.0}

historial_datos = []
MAX_MUESTRAS = 40

vel_x, vel_y, vel_z = 0.0, 0.0, 0.0
ultimo_tiempo_ms = time.ticks_ms()
segundos_operacion = 0.0

def leer_sensores():
    global pulsos_encoder, vel_x, vel_y, vel_z, ultimo_tiempo_ms, segundos_operacion

    ahora_ms = time.ticks_ms()
    dt = time.ticks_diff(ahora_ms, ultimo_tiempo_ms) / 1000.0
    if dt <= 0:
        dt = 0.5
    ultimo_tiempo_ms = ahora_ms

    if not estado["activo"]:
        pulsos_encoder = 0
        return

    ax_g = imu.accel.x
    ay_g = imu.accel.y
    az_g = imu.accel.z - 1.0

    vel_x = 0.8 * (vel_x + (ax_g * 9.81) * dt)
    vel_y = 0.8 * (vel_y + (ay_g * 9.81) * dt)
    vel_z = 0.8 * (vel_z + (az_g * 9.81) * dt)
    v_rms = math.sqrt(vel_x**2 + vel_y**2 + vel_z**2) * 1000.0

    temp = imu.temperature
    ruido_db = 30.0 + (adc_sound.read_u16() / 65535.0) * 100.0
    corriente = (adc_current.read_u16() / 65535.0) * 30.0
    voltaje = (adc_voltage.read_u16() / 65535.0) * 250.0

    pulsos = pulsos_encoder
    pulsos_encoder = 0
    rpm = (pulsos / PULSOS_POR_VUELTA) * (60.0 / dt)

    if rpm > 10 or corriente > 0.5:
        segundos_operacion += dt
    horas = segundos_operacion / 3600.0
    autonomia = max(0.0, 100.0 - (horas / 2000.0) * 100.0)

    if v_rms <= 1.4:
        zona, cond = "A", "BUENO (Operacion optima)"
    elif v_rms <= 2.8:
        zona, cond = "B", "SATISFACTORIO (Operacion continua)"
    elif v_rms <= 4.5:
        zona, cond = "C", "INSATISFACTORIO (Programar mantenimiento)"
    else:
        zona, cond = "D", "INACEPTABLE (Peligro - Detener)"

    alertas = []
    if v_rms > LIMITES["v_rms_max"]:
        alertas.append(f"Vibracion Zona {zona}: {v_rms:.2f} mm/s")
    if temp > LIMITES["temp_max"]:
        alertas.append(f"Temp alta: {temp:.1f} C")
    if ruido_db > LIMITES["ruido_max"]:
        alertas.append(f"Ruido alto: {ruido_db:.1f} dB")
    if corriente > LIMITES["corr_max"]:
        alertas.append(f"Sobrecorriente: {corriente:.2f} A")

    estado["ax"] = round(ax_g, 3)
    estado["ay"] = round(ay_g, 3)
    estado["az"] = round(az_g, 3)
    estado["v_rms"] = round(v_rms, 2)
    estado["temp"] = round(temp, 1)
    estado["ruido"] = round(ruido_db, 1)
    estado["rpm"] = round(rpm, 1)
    estado["corriente"] = round(corriente, 2)
    estado["voltaje"] = round(voltaje, 1)
    estado["horas_trabajo"] = round(horas, 3)
    estado["autonomia_est"] = round(autonomia, 1)
    estado["zona_iso"] = zona
    estado["condicion_iso"] = cond
    estado["alertas"] = alertas

    t = time.localtime()
    fh = f"{t[0]:04d}-{t[1]:02d}-{t[2]:02d} {t[3]:02d}:{t[4]:02d}:{t[5]:02d}"
    historial_datos.append((
        fh, estado["ax"], estado["ay"], estado["az"], estado["v_rms"],
        estado["temp"], estado["ruido"], estado["rpm"], estado["corriente"], estado["voltaje"]
    ))
    if len(historial_datos) > MAX_MUESTRAS:
        historial_datos.pop(0)

# ==============================================================================
# 4. FUNCIONES DE ENVÍO EN STREAMING (BAJO CONSUMO DE RAM)
# ==============================================================================
def enviar_archivo(client, filename, reemplazar=None):
    header = "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n"
    client.send(header.encode('utf-8'))
    with open(filename, "r") as f:
        while True:
            chunk = f.read(512)
            if not chunk:
                break
            if reemplazar:
                chunk = chunk.replace(reemplazar[0], reemplazar[1])
            client.sendall(chunk.encode('utf-8'))
    gc.collect()

def enviar_csv_stream(client):
    header = "HTTP/1.1 200 OK\r\nContent-Type: text/csv\r\nContent-Disposition: attachment; filename=\"datos_maquina_7kw.csv\"\r\nConnection: close\r\n\r\nFecha_Hora,Nombre_Variable,Valor,Sensor\n"
    client.send(header.encode('utf-8'))
    variables = (
        ("Aceleracion_X_g", "Acelerometro_MPU6050"),
        ("Aceleracion_Y_g", "Acelerometro_MPU6050"),
        ("Aceleracion_Z_g", "Acelerometro_MPU6050"),
        ("Velocidad_RMS_mms", "Acelerometro_MPU6050"),
        ("Temperatura_C", "Termometro_MPU6050"),
        ("Ruido_dB", "Sonometro_ADC26"),
        ("Velocidad_RPM", "Encoder_GP15"),
        ("Corriente_A", "Transductor_I_ADC27"),
        ("Voltaje_V", "Transductor_V_ADC28")
    )
    for m in historial_datos:
        fh = m[0]
        for idx, item in enumerate(variables):
            linea = f"{fh},{item[0]},{m[idx + 1]},{item[1]}\n"
            client.sendall(linea.encode('utf-8'))
    gc.collect()

def enviar_reporte_stream(client):
    t = time.localtime()
    fecha = f"{t[0]:04d}-{t[1]:02d}-{t[2]:02d} {t[3]:02d}:{t[4]:02d}:{t[5]:02d}"
    partes = [
        "HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nConnection: close\r\n\r\n",
        "<!DOCTYPE html><html lang='es'><head><meta charset='UTF-8'><title>Reporte ISO 20816</title>",
        "<style>body{font-family:Arial;margin:30px}table{width:100%;border-collapse:collapse}th,td{border:1px solid #ccc;padding:8px;text-align:left}th{background:#eee}</style></head>",
        "<body onload='window.print()'><h2>Reporte Condicion Maquina Rotatoria 7 kW (ISO 20816-3)</h2>",
        f"<p><b>Fecha:</b> {fecha} | <b>Zona ISO:</b> ZONA {estado['zona_iso']} - {estado['condicion_iso']}</p>",
        f"<p><b>Velocidad Vibratoria RMS:</b> {estado['v_rms']} mm/s</p>",
        "<table><tr><th>Variable</th><th>Valor</th><th>Sensor</th><th>Limite</th></tr>",
        f"<tr><td>Aceleracion X,Y,Z</td><td>{estado['ax']}g, {estado['ay']}g, {estado['az']}g</td><td>MPU6050</td><td>-</td></tr>",
        f"<tr><td>Temperatura</td><td>{estado['temp']} C</td><td>Termometro MPU6050</td><td>{LIMITES['temp_max']} C</td></tr>",
        f"<tr><td>Ruido</td><td>{estado['ruido']} dB</td><td>Sonometro ADC26</td><td>{LIMITES['ruido_max']} dB</td></tr>",
        f"<tr><td>Velocidad</td><td>{estado['rpm']} RPM</td><td>Encoder GP15</td><td>-</td></tr>",
        f"<tr><td>Autonomia / Horas</td><td>{estado['autonomia_est']}% ({estado['horas_trabajo']} h)</td><td>Encoder/Timer</td><td>2000 h</td></tr>",
        f"<tr><td>Corriente / Voltaje</td><td>{estado['corriente']} A / {estado['voltaje']} V</td><td>Transductores ADC</td><td>{LIMITES['corr_max']} A</td></tr>",
        "</table></body></html>"
    ]
    for p in partes:
        client.sendall(p.encode('utf-8'))
    gc.collect()

def enviar_json(client, obj):
    payload = json.dumps(obj)
    header = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n"
    client.send(header.encode('utf-8'))
    client.sendall(payload.encode('utf-8'))
    gc.collect()

# ==============================================================================
# 5. CONEXIÓN WIFI Y SERVIDOR
# ==============================================================================
def connect():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    wlan.connect(SSID, PASSWORD)
    while not wlan.isconnected():
        print('Conectando a WiFi...')
        time.sleep(1)
    ip = wlan.ifconfig()[0]
    print(f'Conectado en http://{ip}')
    return ip

def open_socket(ip):
    connection = socket.socket()
    connection.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    connection.bind((ip, 80))
    connection.listen(2)
    connection.settimeout(0.5)
    return connection

def serve(connection):
    while True:
        leer_sensores()
        gc.collect()

        try:
            client, _ = connection.accept()
        except OSError:
            continue

        try:
            client.settimeout(1.0)
            req_bytes = client.recv(512)
            if not req_bytes:
                client.close()
                continue

            request = req_bytes.decode('utf-8', 'ignore')
            if request.startswith("POST") and "\r\n\r\n" in request:
                if not request.split("\r\n\r\n", 1)[1]:
                    time.sleep(0.05)
                    try:
                        request += client.recv(256).decode('utf-8', 'ignore')
                    except OSError:
                        pass

            primera_linea = request.split('\r\n')[0]
            partes = primera_linea.split(' ')
            if len(partes) < 2:
                client.close()
                continue
            metodo, ruta = partes[0], partes[1]

            autenticado = ("session=ok" in request)

            if metodo == "POST" and ruta == "/login":
                cuerpo = request.split('\r\n\r\n')[-1]
                if f"user={WEB_USER}" in cuerpo and f"pass={WEB_PASS}" in cuerpo:
                    resp = "HTTP/1.1 302 Found\r\nLocation: /\r\nSet-Cookie: session=ok; Path=/\r\nConnection: close\r\n\r\n"
                    client.send(resp.encode('utf-8'))
                else:
                    enviar_archivo(client, "login.html", ("__ERROR__", "Credenciales incorrectas"))

            elif not autenticado:
                enviar_archivo(client, "login.html", ("__ERROR__", ""))

            elif ruta == "/data":
                enviar_json(client, estado)

            elif ruta == "/toggle":
                estado["activo"] = not estado["activo"]
                enviar_json(client, {"activo": estado["activo"]})

            elif ruta == "/reporte":
                enviar_reporte_stream(client)

            elif ruta == "/csv":
                enviar_csv_stream(client)

            else:
                enviar_archivo(client, "dashboard.html")

        except Exception as e:
            print("Error atendiendo cliente:", e)
        finally:
            client.close()
            gc.collect()

try:
    ip = connect()
    connection = open_socket(ip)
    serve(connection)
except KeyboardInterrupt:
    print("Servidor detenido")
