#|                            /\										|#
#|                           /  \										|#
#|                     _____/ /\ \										|#
#|                    \#####| |#\ \__									|#
#|                     \####| |###\##|									|#
#|                      \###| |####|#|									|#
#|                       \##|_|####|#|									|#
#|                        \##/  ___/#/									|#
#|                         \#| |###|#|									|#
#|                          \| |###/									|#
#|                           \ |__/										|#
#|                            \/										|#
#|																		|#
#|    __  __  ____    _          ____            _                 		|#
#|   |  \/  ||  _ \  / \        / ___| _   _ ___| |_ ___ _ __ ___  		|#
#|   | |\/| || |_) |/ _ \  ____ \___ \| | | / __| __/ _ \ '_ ` _ \ 		|#
#|   | |  | ||  __// ___ \|____| ___) | |_| \__ \ ||  __/ | | | | |		|#
#|   |_|  |_||_|  /_/   \_\     |____/ \__, |___/\__\___|_| |_| |_|		|#
#|                                     |___/                       		|#


from machine import I2C, Pin, ADC
from imu import MPU6050
import time, socket, network, sys, math, gc, json
import urequests as requests

gc.enable()

# ==============================================================================
# 1. CONFIGURACIÓN DE RED, API Y TIMEOUT
# ==============================================================================
SSID            = ''
PASSWORD        = ''
API_ENDPOINT    = 'http://192.168.1'
TIMEOUT_WIFI_S  = 15
INTERVALO_MS    = 2000

# ==============================================================================
# 2. HARDWARE: SENSORES E INTERFAZ PLC (24V -> 3.3V OPTOACOPLADA)
# ==============================================================================
i2c = I2C(0, scl=Pin(5), sda=Pin(4), freq=400000)
imu = MPU6050(i2c)

adc_termistor   = ADC(Pin(26))  # GP26: Termistor NTC 10k
adc_sonometro   = ADC(Pin(27))  # GP27: Sonómetro analógico
adc_transductor = ADC(Pin(28))  # GP28: Transductor Corriente / Voltaje
mux_sel         = Pin(14, Pin.OUT, value=0) # GP14: 0 = Corriente, 1 = Voltaje

pin_encoder = Pin(15, Pin.IN, Pin.PULL_UP)
pulsos_enc  = 0
PPR         = 20

def irq_encoder(pin):
    global pulsos_enc
    pulsos_enc += 1

pin_encoder.irq(trigger=Pin.IRQ_RISING, handler=irq_encoder)

plc_in_run      = Pin(16, Pin.IN, Pin.PULL_DOWN)
plc_in_falla    = Pin(17, Pin.IN, Pin.PULL_DOWN)
plc_out_habil   = Pin(18, Pin.OUT, value=1)
plc_out_alerta  = Pin(19, Pin.OUT, value=0)

# ==============================================================================
# 3. VARIABLES DE PROCESO Y LÍMITES (ISO 20816-3 GRUPO 4: 7 kW)
# ==============================================================================
datos = {
    "activo": 1, "plc_run": 0, "plc_falla": 0,
    "ax": 0.0, "ay": 0.0, "az": 0.0, "v_rms": 0.0,
    "temp": 0.0, "ruido": 0.0, "rpm": 0.0,
    "corr": 0.0, "volt": 0.0, "zona": "A"
}

vx, vy, vz = 0.0, 0.0, 0.0
t_prev_ms  = time.ticks_ms()
t_envio_ms = 0

def leer_termistor_c(raw_u16):
    if raw_u16 <= 100 or raw_u16 >= 65400:
        return 0.0
    r_ntc = 10000.0 * (65535.0 / raw_u16 - 1.0)
    inv_t = (1.0 / 298.15) + (1.0 / 3950.0) * math.log(r_ntc / 10000.0)
    return (1.0 / inv_t) - 273.15

def capturar_datos():
    global pulsos_enc, vx, vy, vz, t_prev_ms

    ahora = time.ticks_ms()
    dt = time.ticks_diff(ahora, t_prev_ms) / 1000.0
    if dt <= 0:
        dt = 0.5
    t_prev_ms = ahora

    datos["plc_run"]   = plc_in_run.value()
    datos["plc_falla"] = plc_in_falla.value()
    plc_out_habil.value(datos["activo"])

    if not datos["activo"]:
        pulsos_enc = 0
        return

    ax = imu.accel.x
    ay = imu.accel.y
    az = imu.accel.z - 1.0
    vx = 0.8 * (vx + ax * 9.81 * dt)
    vy = 0.8 * (vy + ay * 9.81 * dt)
    vz = 0.8 * (vz + az * 9.81 * dt)
    v_rms = math.sqrt(vx*vx + vy*vy + vz*vz) * 1000.0

    temp = leer_termistor_c(adc_termistor.read_u16())
    ruido = 30.0 + (adc_sonometro.read_u16() / 65535.0) * 100.0

    p = pulsos_enc
    pulsos_enc = 0
    rpm = (p / PPR) * (60.0 / dt)

    mux_sel.value(0)
    time.sleep_us(50)
    corr = (adc_transductor.read_u16() / 65535.0) * 30.0

    mux_sel.value(1)
    time.sleep_us(50)
    volt = (adc_transductor.read_u16() / 65535.0) * 250.0

    zona = "A" if v_rms <= 1.4 else ("B" if v_rms <= 2.8 else ("C" if v_rms <= 4.5 else "D"))
    alerta = (v_rms > 2.8) or (temp > 75.0) or (ruido > 85.0) or (corr > 15.0)
    plc_out_alerta.value(1 if alerta else 0)

    datos["ax"]    = round(ax, 3)
    datos["ay"]    = round(ay, 3)
    datos["az"]    = round(az, 3)
    datos["v_rms"] = round(v_rms, 2)
    datos["temp"]  = round(temp, 1)
    datos["ruido"] = round(ruido, 1)
    datos["rpm"]   = round(rpm, 1)
    datos["corr"]  = round(corr, 2)
    datos["volt"]  = round(volt, 1)
    datos["zona"]  = zona

# ==============================================================================
# 4. CONSOLA EN TIEMPO REAL Y ENVÍO A API / BASE DE DATOS
# ==============================================================================
pausa_api_hasta = 0

def transferir_y_mostrar():
    global t_envio_ms, pausa_api_hasta
    ahora = time.ticks_ms()
    if time.ticks_diff(ahora, t_envio_ms) < INTERVALO_MS:
        return
    t_envio_ms = ahora

    print(
        "[TX] Act:", datos["activo"],
        "PLC(Run:", datos["plc_run"], "Err:", datos["plc_falla"], ") |",
        "Acc:", datos["ax"], datos["ay"], datos["az"],
        "Vrms:", datos["v_rms"], "Zona:", datos["zona"], "|",
        "T:", datos["temp"], "C Ruido:", datos["ruido"], "dB RPM:", datos["rpm"], "|",
        "I:", datos["corr"], "A V:", datos["volt"], "V"
    )

    if not datos["activo"] or time.ticks_diff(pausa_api_hasta, ahora) > 0:
        return

    try:
        res = requests.post(
            API_ENDPOINT,
            data=json.dumps(datos),
            headers={"Content-Type": "application/json"},
            timeout=0.8
        )
        print("[API] HTTP:", res.status_code)
        res.close()
    except Exception as e:
        print("[API] Sin conexion (reintentando en 10s):", e)
        pausa_api_hasta = time.ticks_add(ahora, 10000)
    finally:
        gc.collect()


# ==============================================================================
# 5. INTERFAZ WEB ULTRALIGERA (SIN BACKTICKS PARA EVITAR SYNTAXERROR)
# ==============================================================================
HTML_MIN = (
    "<!DOCTYPE html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>MPA-SYSTEM 7kW</title>"
    "<style>body{font-family:monospace;background:#111;color:#eee;padding:15px}"
    "button{padding:12px 20px;font-size:16px;font-weight:bold;border:none;border-radius:5px;cursor:pointer;color:#fff}"
    ".on{background:#16a34a}.off{background:#dc2626}"
    "pre{background:#222;padding:12px;border-radius:6px;font-size:14px}</style></head>"
    "<body><h3>MPA-SYSTEM | Telemetria Tiempo Real</h3>"
    "<button id='b' class='on' onclick=\"fetch('/toggle').then(u)\">ENCENDIDO</button>"
    "<pre id='p'>Cargando...</pre>"
    "<script>function u(){fetch('/d').then(function(r){return r.json()}).then(function(d){"
    "var b=document.getElementById('b');"
    "b.textContent=d.activo?'SISTEMA: ENCENDIDO (Apagar)':'SISTEMA: APAGADO (Encender)';"
    "b.className=d.activo?'on':'off';"
    "document.getElementById('p').textContent="
    "'Estado PLC   : RUN='+d.plc_run+' | FALLA='+d.plc_falla+'\\n'+"
    "'Aceleracion  : X='+d.ax+'g  Y='+d.ay+'g  Z='+d.az+'g\\n'+"
    "'Vibracion ISO: '+d.v_rms+' mm/s (Zona '+d.zona+')\\n'+"
    "'Termistor    : '+d.temp+' C\\n'+"
    "'Sonometro    : '+d.ruido+' dB\\n'+"
    "'Encoder      : '+d.rpm+' RPM\\n'+"
    "'Transductor  : '+d.corr+' A | '+d.volt+' V';"
    "})}setInterval(u,1000);u();</script></body></html>"
)

# ==============================================================================
# 6. CONEXIÓN WIFI (DETIENE EL PROCESO SI NO CONECTA EN 15 SEGUNDOS)
# ==============================================================================
def conectar_wifi():
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    wlan.connect(SSID, PASSWORD)
    inicio = time.ticks_ms()

    while not wlan.isconnected():
        transcurrido = time.ticks_diff(time.ticks_ms(), inicio) / 1000.0
        if transcurrido >= TIMEOUT_WIFI_S:
            print("[ERROR] Timeout de 15s alcanzado. Deteniendo proceso.")
            wlan.active(False)
            sys.exit(1)
        print("Conectando WiFi...", round(transcurrido, 1), "s /", TIMEOUT_WIFI_S, "s")
        time.sleep(0.5)

    ip = wlan.ifconfig()[0]
    print("[OK] Conectado en http://" + ip)
    return ip

def iniciar_servidor(ip):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', 80))
    srv.listen(3)
    srv.settimeout(0.1)
    print("[WEB] Servidor listo en http://" + ip)

    while True:
        capturar_datos()
        transferir_y_mostrar()
        gc.collect()

        try:
            cl, addr = srv.accept()
        except OSError:
            continue

        try:
            cl.settimeout(1.5)
            req = cl.recv(512).decode('utf-8', 'ignore')
            if not req:
                cl.close()
                continue

            linea = req.split('\r\n')[0]
            partes = linea.split(' ')
            ruta = partes[1] if len(partes) > 1 else '/'

            if ruta == '/d':
                body = json.dumps(datos)
                cl.send(b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n")
                cl.sendall(body.encode('utf-8'))
            elif ruta == '/toggle':
                datos["activo"] = 0 if datos["activo"] else 1
                plc_out_habil.value(datos["activo"])
                cl.send(b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"ok\":1}")
            elif ruta == '/favicon.ico':
                cl.send(b"HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n")
            else:
                cl.send(b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n")
                cl.sendall(HTML_MIN.encode('utf-8'))
        except Exception as e:
            print("[WEB] Error:", e)
        finally:
            cl.close()
            gc.collect()


try:
    ip_local = conectar_wifi()
    iniciar_servidor(ip_local)
except KeyboardInterrupt:
    plc_out_habil.value(0)
    print("Proceso detenido manualmente.")

