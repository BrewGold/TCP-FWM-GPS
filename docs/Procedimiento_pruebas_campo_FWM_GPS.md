# Procedimiento de pruebas y puesta en servicio FWM + GPS

Fecha de preparación: 2026-12-03. Aplicación: TCP-FWM-GPS Rev.4.1.
Registrar la revisión **realmente instalada** antes de aplicar sus límites.

## 1. Objetivo y alcance

Localizar y corregir el fallo del conjunto, separando las revisiones probadas.
El historial aclarado por el usuario el 2026-12-03 es:

| Revisión | Prueba comunicada | Resultado / pendiente |
|---|---|---|
| 4.0 | Red completa, con el equipo físico | Funcionaba inicialmente; aproximadamente al minuto el programa quedaba inactivo, descrito por el usuario como «saturación» |
| 4.1 | Usada por el usuario solo con simulador, sin Compact15 | No hay todavía validación con la Compact15 física; identificar simulador, versión y duración |

**Precisión posterior del síntoma:** el GPS funciona durante horas sin fallos
con el programa del portátil cuando está solo. Al unirlo con Compact15 no se
puede pasar al proceso de uso del controlador. Esta es la reproducción
prioritaria: documentar pantalla y detección del controlador, no limitarse a
esperar una congelación después de comenzar a trabajar.
Registrar qué revisión corresponde a cada intento para distinguir este bloqueo
de inicialización del episodio de inactividad al minuto descrito anteriormente.

La descripción anterior de ausencia de GPS/controlador en la pantalla no debe
presentarse como un fallo de integración demostrado de la **4.1**.
Tampoco está demostrado que la inactividad de la 4.0 sea saturación de TCP,
memoria, CPU o una cola: es un síntoma pendiente de correlacionar con evidencia.
La primera validación objetivo en cliente será **4.1 + Compact15 física**,
sin declarar que resolverá el bloqueo por haber pasado pruebas simuladas.

**Aclaración aportada el 2026-12-03:** el cliente ya utiliza habitualmente la
secuencia de arranque del manual y la ha tenido en cuenta al aparecer el fallo.
No se parte de que haya abierto DDC antes de tiempo. Se conserva esa secuencia
como condición de referencia, no como solución propuesta ni causa confirmada.
El GPS puede permanecer conectado al switch durante el arranque.

La prioridad de la visita es comparar el tráfico individual con el conjunto,
verificar las identidades reales y la fuente GPS `Server`, y localizar qué
comunicación no se establece o se interrumpe al integrar los dos equipos.
No basta con inicializar: hay que superar ampliamente el minuto en que fallaba
la 4.0 y completar la prueba sostenida del apartado 8 **una vez resuelta la
entrada al modo de uso**. No dedicar la visita a repetir horas de GPS aislado:
la fase A es una referencia corta para comparar con el conjunto.

Topología que se va a probar:

```text
Portátil Windows ---- switch ---- controlador del equipo FWM
                         |
                         +------ TCP-FWM-GPS (Arduino + GNSS)
```

Esquema lógico: si el equipo tiene Compact15 y Remote Control Box, conservar
su cableado original entre ambos; el switch se conecta al lado «PC» de la
caja según el manual. No tratar sus RJ45 como intercambiables.

En este documento, **equipo FWM** es el controlador físico Dynatest;
**programa FWM** es la aplicación Windows. No confundir sus conexiones con
los dos servicios del Arduino: NMEA y diagnóstico.

El objetivo es entregar el conjunto funcionando y documentar la configuración
final. Si no se consigue, hay que identificar la primera prueba que falla y
conservar evidencia para continuar sin repetir toda la visita.

**No dar por hecho un conflicto de IP/MAC ni un fallo del programa.**
Comprobar identidades reales, conectividad y tráfico en cada fase.
Reservar unas dos horas para diagnóstico, más la validación operativa acordada.

## 2. Preparación antes de la visita

- [ ] Confirmar disponibilidad del operador y autorización para cambios de
  red, capturas y reinicios. Acordar cómo se realizará una prueba operativa segura.
- [ ] Llevar portátil con cargador, credenciales autorizadas y espacio libre;
  descargar esta guía y los manuales para trabajar sin Internet.
- [ ] Llevar switch y fuente conocidos, tres cables Ethernet comprobados,
  cable USB-C de datos y alimentación adecuada para el GPS. Etiquetar cables.
- [ ] Tener Wireshark con Npcap instalado y comprobar que captura la interfaz
  Ethernet antes de salir. No instalar componentes durante una medida.
- [ ] Llevar PuTTY portable u otra terminal TCP que permita **registro a
  fichero**, y [DiagTelnetWin](../tools/DiagTelnetWin/README.md) ya compilado.
  No depender del SDK de .NET ni del acceso a Internet en casa del cliente.
- [ ] Disponer de la configuración que permite funcionar a cada equipo por
  separado y una copia de la configuración del cliente TCP/COM, si existe.
- [ ] Tener identificados versión de Windows, versión del programa Dynatest,
  modelo del controlador, puertos de comunicación oficiales y responsable de soporte.
- [ ] Llevar firmware conocido y procedimiento de recuperación como reserva;
  **no actualizar firmware, reinstalar FWM ni restaurar UM980 como primer paso**.

Los instaladores documentados están en
[Programa FWM](../firmware/Programa_FWM/README.md); no se incluyen en el
repositorio. Verificar la versión instalada, no sustituirla automáticamente.

### Seguridad y conservación

Mantener el vehículo inmovilizado y el equipo sin ciclo de golpe/actuación
durante las pruebas de red. Solo un operador autorizado realizará después
las comprobaciones funcionales conforme al manual del fabricante.
No abrir cajas, cambiar niveles eléctricos ni conectar TTL a RS232.
Conectar la antena con el equipo apagado y trabajar con cielo despejado.

No conectar el banco a la red corporativa del cliente sin autorización.
No desactivar globalmente firewall, antivirus ni políticas de seguridad.
No cambiar la IP del controlador FWM a ciegas. Cambiar **una sola variable**
cada vez, registrar el antes/después y prever cómo deshacer el cambio.

Las capturas y los logs pueden incluir coordenadas, IP y datos del cliente.
Guardarlos localmente y compartirlos solo por el canal autorizado, no en
una PR o repositorio público.

## 3. Hoja de configuración y evidencia inicial

Completar con valores reales; no copiar las direcciones de la simulación.

| Dato | Portátil Ethernet | TCP-FWM-GPS | Controlador FWM |
|---|---|---|---|
| Modelo / identificador | ______ | ______ | ______ |
| Versión de firmware / software | Windows: ______ | ______ | ______ |
| IP / máscara | ______ | ______ | ______ |
| DHCP o estática | ______ | ______ | ______ |
| MAC Ethernet | ______ | ______ | ______ |
| Puerto TCP / rol cliente-servidor | Según aplicación | Servidor NMEA: ______ | Según fabricante: ______ |
| Puerto de diagnóstico | No aplica | ______ | Si existe: ______ |
| Puerto físico del switch / cable | ______ | ______ | ______ |

| Aplicaciones Windows | Valor |
|---|---|
| Programa FWM, versión y perfil | ______ |
| Cliente o puente TCP/COM, versión | ______ / No existe |
| Destino GPS configurado (IP:puerto) | ______ |
| Destino FWM configurado (IP:puerto) | ______ |
| COM virtual y aplicación que lo abre, si aplica | ______ / No aplica |
| Tiempo habitual de inicialización por separado | ______ |
| Simulador usado con 4.1, versión y duración ensayada | ______ |
| Wi-Fi, VPN y otros adaptadores activos | ______ |

### Lo que especifica el manual Dynatest

Fuente: [Manual DynaTest FWD.pdf](Manual%20DynaTest%20FWD.pdf),
`FwdMan2.8.17`, fecha 2017-06-19. Las referencias siguientes indican
**página del PDF** y, entre paréntesis, numeración impresa.
Confirmar que la electrónica del cliente es **Compact15/CP15** y que su
versión DDC conserva estas opciones; no extrapolar a otra unidad.

| Tema | Indicación del manual y consecuencia para la prueba | Referencia |
|---|---|---|
| Comunicación del controlador | PC y Compact15 se comunican por Ethernet/TCP-IP; contempla conexión directa o mediante router | §3.2, PDF 34 (3-22) |
| Direccionamiento del PC | El ejemplo directo muestra **PC 192.168.1.99, máscara 255.255.255.0**, gateway y DNS vacíos; con router base 192.168.1.1 describe asignación por este | §3.2, PDF 34 (3-22), figura |
| Caja de control remoto | CP15 → conector «CP15» de Remote Control Box; conector «PC» → red del ordenador. Distingue cable estándar y cruzado según montaje | §7.2.1, PDF 65 (7-53) |
| Orden de arranque | PC listo, PARK/ALARM activo, encender CP15, primer pitido a unos 30 s; esperar al menos un minuto antes de abrir DDC; después aparece otro pitido | §9.1, PDF 68 (9-56) |
| Quién inicia la comunicación | Tras BIOS/DOS, arranca CP15BOOT; al detectar el host solicita conexión. Una vez DDC la establece, arranca CP15MAIN | §15.4, PDF 142 (15-130) |
| Identificación del host | Al cambiar de ordenador, CP15 debe obtener su «Computer Name»; puede prolongarse el primer arranque | §15.5, PDF 142 (15-130) |
| Fuente del GPS | `Embedded`: GPS conectado a CP15; `Local`: conectado al ordenador; `Server`: servidor GPS Ethernet | §4.3.10, PDF 51 (4-39) |
| GPS Ethernet de ejemplo | Configura un Trimble BX982 con IP 192.168.1.19, NMEA/GGA a 10 Hz y escucha 15919; DDC apunta a ese servidor y puerto | §14.1.3, PDF 130–132 (14-118 a 14-120) |
| Datos GPS admitidos | GGA, como máximo 10 Hz; a 10 Hz no deben enviarse otras sentencias por esa salida. Admite GPS Ethernet en switch del vehículo | §18.1.2, PDF 162 (18-150) |
| Esperas de DDC | `Autostart` lanza FwdWin/applets tras establecer comunicación; `Last COM Port` puede causar demora con algunos drivers serie/Bluetooth | §4.1.5, PDF 39 (4-27) |
| Pantalla de entrada DDC | Si el número de serie FWD sigue pálido, revisar comunicación/alimentación/PARK; los iconos permiten elegir qué applets se lanzan con Start | §9.3–§9.3.1, PDF 69 (9-57) |
| Timeout del controlador | Error 603: comprobar arranque, cables, alimentación, adaptador y `Setup → Processor → Embedded` | §20, PDF 183–184 (20-171 a 20-172) |

**No asignar 192.168.1.99 al controlador:** es la IP del **PC en la figura**.
Tampoco copiar 192.168.1.19 al Arduino: es un ejemplo de otro receptor.
Verificar disponibilidad y configuración real antes de usar cualquier dirección.
Un switch no sustituye al DHCP del router mencionado por el manual.

El manual no identifica en estos apartados el puerto de aplicación de CP15
ni el protocolo exacto con el que descubre el nombre del ordenador.
**No asumir que CP15 es otro servidor NMEA ni probarlo por 15919/15920**.
Capturar el arranque completo en ambas direcciones, incluidos broadcast/UDP,
en vez de buscar solamente un SYN saliente del portátil.

Para este montaje Ethernet, revisar primero en el applet GPS de DDC:
botón derecho → `Setup` → fuente **`Server`**, IP real del Arduino y puerto
NMEA real (15919 en el firmware base). El manual no exige un puente TCP/COM
para esta vía. Si la instalación ya usa uno, documentarlo y no mantener
ambas vías simultáneas durante la comparación. No introducir el diagnóstico
15920 como fuente GPS.

No copiar el modelo Trimble ni sus ajustes de distancia de antena: son ejemplos.
El Arduino puede aplicar ya la corrección antena-pistón; revisar con el técnico
qué punto representan sus coordenadas antes de aplicar otra corrección en DDC.
No modificar geometría ni calibraciones para resolver un fallo de comunicación.

Antes de tocar ajustes de DDC, guardar las bases de configuración con el
programa cerrado según §3.4, PDF 35 (3-23):
`C:\Dynatest\FwdWin\MDB` y `C:\Dynatest\Elements\MDB`, si son las rutas instaladas.
Verificar número de serie/perfil seleccionado. §3.5 advierte que la falta de
la base/licencia de equipo puede dejar DDC en modo simulador.
No compartir estas bases del cliente en el repositorio.

### Arranque de referencia Compact15

El cliente indica que ya sigue este procedimiento. Registrar su ejecución
sin convertir su repetición en el diagnóstico principal del fallo conjunto.

Con el equipo estacionado y asegurado por el operador, seguir §9.1:

1. Partir del estado de apagado seguro indicado por el fabricante.
2. Encender el portátil y esperar a que Windows esté listo; DDC aún cerrado.
3. Confirmar con el operador que PARK/ALARM está activo. No puentearlo:
   es una condición de seguridad, no un ajuste de red.
4. Conservar el cableado de Remote Control Box, encender CP15 desde ella
   y registrar primer pitido y LED. El manual sitúa ese pitido a unos 30 s.
5. Esperar al menos un minuto como indica el manual antes de abrir DDC;
   como pauta conservadora de esta visita, contarlo desde el primer pitido.
6. Abrir DDC y registrar el segundo pitido, el número de serie mostrado,
   la comunicación establecida y la pantalla alcanzada.

Anotar `hostname` del portátil y si es el equipo habitual de la instalación.
No cambiar nombre, dominio o grupo de trabajo durante el ensayo sin un plan
aprobado. La dependencia del nombre es documentada; que sea la causa aquí
**sigue siendo una hipótesis**.

El manual de 2017 propone permisos amplios de firewall y exclusiones de
antivirus (§3.1/§3.3). No trasladarlos automáticamente al cliente:
si la evidencia apunta a bloqueo, revisar reglas de DDC, perfil de red y
eventos con el administrador y aprobar únicamente el alcance necesario.

**Referencia del Arduino Rev.4.1, no valores garantizados de la instalación:**
NMEA `15919`, diagnóstico `15920`; intenta DHCP al arrancar y, si no lo obtiene,
usa `192.168.1.22/24`. La MAC del código base es `DE:AD:BE:EF:FE:ED`.
Un switch por sí solo normalmente **no proporciona DHCP**.
No suponer que la IP de respaldo está libre ni que la MAC del código coincide
con una versión personalizada.

Las IP de los tres nodos deben ser distintas; en esta LAN simple han de
pertenecer a una subred compatible según sus máscaras. Las MAC también
deben ser distintas. **No es necesario que dos servidores con IP diferentes
usen puertos distintos**; no cambiar el puerto FWM sin documentación.

### Preparar el registro en Windows

Abrir **PowerShell**. La siguiente carpeta nueva evita sobrescribir la visita
anterior. Conservar esta misma ventana durante las pruebas:

```powershell
$Caso = Join-Path ([Environment]::GetFolderPath('Desktop')) ('Pruebas-FWM-GPS-' + (Get-Date -Format 'yyyyMMdd-HHmmss'))
New-Item -ItemType Directory -Path $Caso | Out-Null
Start-Transcript -Path (Join-Path $Caso 'sesion-powershell.txt')
Get-Date -Format o
hostname
ipconfig /all
Get-NetAdapter | Format-Table Name, InterfaceDescription, Status, MacAddress, LinkSpeed
route print -4
arp -a
```

Definir las IP reales anotadas arriba. **Editar los textos antes de ejecutar**:

```powershell
$GpsIp = 'IP_REAL_DEL_GPS'
$FwmIp = 'IP_REAL_DEL_CONTROLADOR_FWM'
$GpsNmeaPort = 15919 # Cambiar solo si la instalación usa otro puerto.
$GpsDiagPort = 15920
```

Anotar la interfaz Ethernet usada. Si Wi-Fi/VPN tienen una ruta que se solapa
con la red del equipo, registrar primero la situación y probar temporalmente
sin esa conexión **solo con autorización y acceso local**; restaurarla al final.
Una IP `169.254.x.x` indica autoconfiguración, no que todos estén en la misma red.

## 4. Secuencia de pruebas: no saltar etapas

Al empezar cada fase: anotar hora y configuración, cerrar las conexiones de
prueba anteriores y crear una captura nueva. Usar siempre el mismo portátil,
switch y cables salvo en la prueba específica de sustitución.
Fotografiar o anotar pantalla, LED de enlace y alimentación.

| Fase | Conexiones al switch | Programa FWM / lectores | Duración orientativa | Condición para avanzar |
|---|---|---|---|---|
| A | Portátil + GPS | FWM cerrado; lector NMEA y un diagnóstico | 2 min con posición | GGA y diagnóstico estables |
| B | Portátil + controlador FWM | Configuración conocida que funciona individualmente | 2 min tras inicializar | Reproducir su funcionamiento de referencia |
| C | Portátil + ambos | FWM y su puente cerrados; lector NMEA y un diagnóstico | 5 min | GPS estable y conectividad FWM comparable con B |
| D | Portátil + ambos | Solo aplicaciones necesarias para FWM | 3 arranques de la aplicación | Ambos detectados e inicialización completa |
| E | Conjunto definitivo | Operación autorizada y reconexión controlada | Al menos 15 min | Aceptación del apartado 8 |

Si una etapa falla, conservar su evidencia antes de reiniciar o cambiar nada.
Seguir el árbol del apartado 7; repetir la misma fase tras **un** cambio.
No interpretar el tiempo propuesto como especificación del fabricante.

### Fase A: GPS solo

Desconectar del switch únicamente el cable del controlador FWM, con el equipo
en situación segura. Mantener el GPS y el portátil en el switch.

```powershell
Get-Date -Format o
ping -n 10 $GpsIp
Test-NetConnection -ComputerName $GpsIp -Port $GpsNmeaPort -InformationLevel Detailed
Test-NetConnection -ComputerName $GpsIp -Port $GpsDiagPort -InformationLevel Detailed
arp -a
```

`Test-NetConnection` abre y cierra una conexión de prueba: esperar a que termine
antes de abrir la terminal. **Un ping fallido no demuestra que el equipo esté
caído** si bloquea ICMP; TCP y la aplicación son la comprobación relevante.

1. Abrir la captura `A-GPS-solo.pcapng` según el apartado 5.
2. Abrir en PuTTY una conexión **Raw** al GPS, puerto NMEA. Habilitar registro
   de toda la salida en `A-NMEA.txt`. **No escribir comandos en NMEA**.
3. Confirmar sentencias `$GPGGA,...*HH` completas. Registrar una muestra,
   coordenadas plausibles, fix de salida y continuidad. A frecuencia por
   defecto de 10 Hz se esperan aproximadamente 10 GGA/s; confirmar la
   frecuencia configurada en `status`, no asumirla.
4. Abrir DiagTelnetWin en la IP real y puerto de diagnóstico; exportar
   `A-status.txt` o `.json`. Comprobar `GNSS: OK`, estado de solución,
   IMU y datos de transporte cuando la revisión los publique.
5. Si se usa terminal en vez de DiagTelnetWin, enviar `status` con CRLF.
   **No usar los dos a la vez**: Rev.4.1 admite un solo cliente de diagnóstico.
6. Cerrar ambos lectores y guardar la captura.

NMEA Rev.4.1 permite cuatro clientes por placa. Una prueba que abre conexiones
adicionales puede alterar el caso; cerrar sesiones antes de probar FWM.
La salida conserva el mapeo histórico de fix: HAS en movimiento → 2,
otros fixes válidos en movimiento → 1, LOCKED → 4. No interpretar el 4 de
salida como prueba de RTK real; comprobar HAS/fix de entrada en `status`.

### Fase B: controlador FWM solo

Cerrar lectores GPS y desconectar su cable Ethernet. Conectar el controlador
FWM al **mismo switch** y usar la configuración conocida que funciona.
No asumir puertos ni enviar comandos al controlador no documentados.

```powershell
Get-Date -Format o
ping -n 10 $FwmIp
arp -a
```

1. Capturar `B-FWM-solo.pcapng`, iniciar las aplicaciones normalmente necesarias
   y anotar hora de inicio, pantalla alcanzada y tiempo.
2. Seguir el arranque de referencia CP15 del apartado 3, si es el modelo
   instalado. Registrar primer/segundo pitido y estado PARK/ALARM.
   Si el fabricante permite trabajar sin GPS, utilizar su modo documentado
   y registrar ese ajuste. Si requiere GPS, distinguir la espera de GPS de un
   fallo de comunicación del controlador. **No inventar un modo ni exigir una
   inicialización imposible sin GPS**.
3. Anotar las IP, protocolos y puertos realmente usados en **ambas direcciones**
   en la captura y los ajustes del programa; establecer así la referencia
   del controlador. CP15 puede solicitar la conexión al portátil.
4. Cerrar ordenadamente el programa y cualquier puente TCP/COM.
5. Guardar captura y configuración. No reinstalar el software.

Si el funcionamiento individual comunicado no se reproduce con este switch,
comparar con su conexión original antes de avanzar: hay una diferencia de banco.

### Fase C: ambos conectados, sin programa FWM

Conectar GPS y controlador al switch. Esperar el arranque normal; mantener
el programa FWM y su puente cerrados. No hacer barridos de puertos del controlador.

```powershell
Get-Date -Format o
ping -n 10 $GpsIp
ping -n 10 $FwmIp
arp -a
route print -4
Test-NetConnection -ComputerName $GpsIp -Port $GpsNmeaPort -InformationLevel Detailed
Test-NetConnection -ComputerName $GpsIp -Port $GpsDiagPort -InformationLevel Detailed
```

1. Capturar `C-ambos-sin-FWM.pcapng` y repetir el lector NMEA y diagnóstico de A
   durante cinco minutos. Exportar `C-status` y guardar `C-NMEA.txt`.
2. Comparar IP→MAC del GPS y controlador con A y B. Las entradas ARP antiguas
   pueden permanecer al desconectar un cable: no tomarlas por respuesta nueva.
   Contrastar con las respuestas ARP efectivas de la captura.
3. Comprobar si cambia una MAC asociada a una IP, si aparecen reinicios del
   GPS o si caen los enlaces del switch al conectar el segundo equipo.
4. Si el controlador tiene un puerto TCP de consulta documentado y no
   exclusivo, se puede comprobar con `Test-NetConnection`. En caso contrario,
   limitar esta fase a la evidencia de enlace/ARP/ICMP y dejar su sesión a D.
5. Cerrar **todos** los lectores y guardar la captura antes de la fase D.

Si el GPS falla aquí sin abrir FWM, el bloqueo no depende únicamente de la
interfaz del programa: seguir red, alimentación, switch y servicios del GPS.
Si el controlador no responde a ping tampoco en B, no usar eso como fallo nuevo.

### Fase D: ambos conectados, programa FWM

#### D0/D1: distinguir detección del controlador y lanzamiento del GPS

Es la comparación prioritaria para el síntoma precisado por el usuario.
Conservar los dos cables Ethernet conectados al switch y el orden de arranque
habitual. No cambiar IP, puertos, firmware o cableado entre los dos intentos.

1. Fotografiar la pantalla inicial DDC: número de serie elegido, su aspecto
   pálido/activo, estado de Start, applet GPS y mensajes exactos.
   §9.3 del manual, PDF 69, asocia el número de serie persistentemente pálido
   con un problema de disponibilidad/comunicación del equipo; no con la calidad
   del fix GPS por sí sola.
2. Guardar el estado original de `Autostart` y del icono GPS. Si la versión
   instalada lo permite y el operador lo autoriza, desactivar temporalmente
   `Autostart` para controlar el inicio manualmente.
3. **D0:** con las aplicaciones anteriores cerradas, dejar el icono del applet
   GPS en gris mediante el selector de DDC y abrir/iniciar el conjunto.
   §9.3.1 documenta que los iconos coloreados se lanzan al pulsar Start.
   Registrar si DDC detecta CP15 y permite pasar al uso. No realizar una
   adquisición que requiera GPS en este ensayo de aislamiento.
4. Cerrar ordenadamente las aplicaciones, sin dejar un proceso GPS previo.
   **D1:** repetir con el icono GPS coloreado, manteniendo el resto igual.
   Capturar separadamente `D0-GPS-no-lanzado.pcapng` y
   `D1-GPS-lanzado.pcapng`, desde antes de abrir DDC.
5. Si D0 permite entrar y D1 no, se ha localizado una diferencia asociada al
   lanzamiento/configuración del applet, **no una causa interna demostrada**.
   Revisar su fuente `Server`, destino y tráfico junto con el del controlador.
6. Si ambos bloquean la detección aun sin lanzar el applet, comparar con B
   manteniendo el foco en el efecto de conectar el dispositivo a la red.
   Un icono gris no demuestra que DDC deje de explorar hardware: comprobar
   las conexiones reales en la captura antes de descartar software.
7. Restaurar los selectores y `Autostart` originales, o los ajustes finales
   acordados. Si esa versión no permite la comparación, marcarla no realizada
   y conservar la evidencia sin forzar modos no soportados.

#### D: ensayo integrado con el GPS habilitado

Restaurar el perfil original completo del programa, incluido GPS si se había
deshabilitado de forma documentada en B. No cambiar puertos durante esta fase.
Registrar revisión instalada y frecuencia NMEA. Mantener el montaje y la
configuración comparables con los usados en 4.0; empezar por 4.1, que aún no
está validada con Compact15 física. No reinstalar 4.0 de forma rutinaria:
solo repetirla si hace falta una referencia y se autoriza la carga/recuperación.

1. Iniciar `D-ambos-con-FWM.pcapng` **antes** de abrir el puente TCP/COM, si
   existe, y el programa FWM. Si se hace un arranque eléctrico autorizado,
   capturar también desde antes de encender CP15 y respetar el apartado 3.
   Abrir solo las aplicaciones necesarias. Para GPS Ethernet directo, verificar
   `Source = Server`, IP del Arduino y NMEA 15919, sin añadir un puente.
2. Anotar las horas de apertura, conexión e inicialización. Si no permite
   pasar al uso, registrar si la espera sucede antes de detectar el número
   de serie, al pulsar Start o al lanzar un applet. Observar al menos
   cinco minutos cada intento, salvo que falle antes; registrar estado a los
   30, 60, 90, 120 y 300 segundos desde la conexión. Si falla, guardar la
   pantalla y el instante, sin reiniciar aún. Distinguir espera de arranque,
   ventana que no responde, pérdida de coordenadas y pérdida del controlador.
3. Registrar las conexiones Windows y sus procesos:

   ```powershell
   Get-Date -Format o
   Get-NetTCPConnection |
     Where-Object { $_.RemoteAddress -in @($GpsIp, $FwmIp) } |
     Format-Table LocalAddress, LocalPort, RemoteAddress, RemotePort, State, OwningProcess
   netstat -ano
   ```

   Para un PID de interés, ejecutar `Get-Process -Id NUMERO_PID` sustituyendo
   el número. Algunas consultas pueden necesitar elevación autorizada.
   Si el fabricante usa UDP, revisarlo en Wireshark: no aparece en esta tabla TCP.

4. Comparar con B: ¿se establece la comunicación entre DDC y el controlador,
   incluida la solicitud de CP15 al ordenador?
   ¿Abre la del GPS? ¿Los destinos coinciden con la hoja de configuración?
   ¿Quién cierra o deja de leer primero? No suponer que la pantalla identifica
   la conexión que realmente está fallando.
5. Solo si hace falta, abrir **un** diagnóstico GPS y exportar `D-status`;
   anotarlo como conexión adicional. No abrir otro lector NMEA para
   demostrar que FWM consume datos: se debe observar **su propio flujo**.
6. Si se bloquea, esperar hasta el timeout documentado o, si no está
   documentado, registrar al menos dos minutos para comparar con B. Guardar
   captura, pantalla, procesos y logs antes de cerrar ordenadamente.
7. Tras obtener un arranque correcto, repetir tres arranques completos de
   la aplicación, cerrando sus conexiones entre intentos. No implica tres
   cortes de alimentación del controlador.

Si reaparece la inactividad alrededor del minuto, abrir el Administrador de
tareas y registrar CPU/memoria del proceso FWM y del puente, si existe,
comparándolas con los primeros segundos. Estos valores no prueban por sí solos
una saturación. Correlacionar la misma hora con ventanas TCP, retransmisiones,
tramas GGA y comunicación CP15. Si se consulta `status`, guardar sus
contadores y su evolución, anotando la conexión adicional.
Conservar la captura original antes de ensayar cambios de frecuencia o formato.

## 5. Captura de tráfico y evidencias mínimas

En Wireshark, elegir la **interfaz Ethernet que usa el portátil**. Iniciar
sin filtro de captura en la LAN de prueba aislada; no capturar redes del
cliente ajenas al ensayo. No hace falta port mirroring para el tráfico entre
el portátil y cada equipo, pero no se verá necesariamente el tráfico
directo entre GPS y controlador.

Guardar cada fase en `$Caso`. Usar como **filtro de visualización**:

```text
arp || udp || (ip.addr == IP_REAL_DEL_GPS) || (ip.addr == IP_REAL_DEL_FWM)
```

Reemplazar los textos por las direcciones numéricas reales. Ese filtro permite
ver también UDP/ICMP, no solo TCP. Se conserva todo UDP de la LAN de prueba
para no ocultar descubrimiento o DHCP con IP aún desconocida; no significa
que el manual confirme que CP15 use UDP. El ARP detecta posibles conflictos.
Para cada conexión TCP de interés: botón derecho → Follow → TCP Stream.

| Qué revisar | Qué permite concluir / límite |
|---|---|
| ARP: misma IP respondida por dos MAC, o MAC que cambia al añadir un equipo | Indicio de conflicto; verificar las identidades de la hoja antes de cambiarlas |
| SYN del portátil y respuesta SYN/ACK | El destino acepta TCP; no demuestra que la aplicación esté inicializada |
| Solicitud de conexión CP15→portátil y respuesta del host | Comparar con B; no limitar el análisis a conexiones iniciadas por Windows |
| SYN repetidos sin respuesta | Revisar destino, ruta, enlace, filtrado o servicio; no identifica por sí solo la causa |
| RST | Identificar quién lo emite y en qué momento; no atribuirlo automáticamente al firmware |
| GPGGA en el flujo que usa FWM o el puente | Los bytes llegan a esa conexión; un ACK TCP no demuestra su procesamiento por FWM |
| Ventana cero desde el portátil | Su extremo TCP no admite más datos; investigar consumo del cliente/puente y duración |
| Retransmisiones o cortes coincidentes en ambos equipos | Correlacionar con enlace, energía y tiempos; Wireshark puede emitir avisos por captura incompleta |
| FIN al cerrar normalmente | Compatible con cierre ordenado; comparar con cierres inesperados durante el fallo |

TCP puede fragmentar una GGA en varios paquetes o agrupar varias en uno.
Comparar el flujo reconstruido con el registro del lector, **no contar paquetes
como sentencias**. El checksum `*HH` NMEA no es el checksum TCP; avisos de
checksum TCP en una captura local pueden deberse a offload.
Conservar también los logs del puente y del programa si estos los proporcionan.

## 6. Comprobaciones y cambios controlados

Aplicar solo la que corresponda a la evidencia; volver a la fase que falló.

| Hallazgo | Acción autorizada y verificación |
|---|---|
| Dos equipos con la misma IP | Reservar una IP libre con el responsable de red; mantener el controlador FWM si es posible, ajustar el equipo configurable y sus clientes según su método documentado; verificar tras reinicio |
| MAC realmente duplicada | Corregir en el dispositivo configurable con su procedimiento/firmware aprobado; cambiar solo la IP o el puerto no soluciona la MAC |
| Un nodo fuera de subred / máscara errónea | Acordar direccionamiento compatible y registrar el cambio; no añadir una segunda puerta de enlace arbitraria |
| Fallo solo en un cable, puerto o switch | Sustituir uno cada vez por el repuesto comprobado y repetir C/D |
| Fallo al conectar la alimentación del segundo equipo | Revisar fuentes, carga, conectores y reinicios con personal autorizado; no puentear masas ni modificar cableado eléctrico |
| Ruta por Wi-Fi/VPN en vez de Ethernet | Con permiso, probar sin la interfaz/ruta competidora y documentar cómo se restauró |
| Regla de seguridad bloquea aplicación concreta | Revisar con el administrador y usar la excepción mínima aprobada; no desactivar protección global |
| GPS funciona con lector, pero FWM/puente no conecta | Revisar su IP/puerto, estado, instancia y perfil; `15919` es NMEA y `15920` solo diagnóstico en el firmware base |
| GPS Ethernet configurado como `Embedded` o `Local` | Guardar ajuste y probar la fuente `Server` documentada, IP real y puerto NMEA; no alterar la interfaz del controlador al cambiar la del GPS |
| DDC queda esperando y CP15 no completa su secuencia | Comparar pitidos, PARK/ALARM, espera de arranque y nombre del host; revisar `Setup → Processor → Embedded` con soporte, sin cambiar calibraciones |
| El puente recibe GPS, pero FWM usa COM virtual | Confirmar par COM configurado, dirección del puente y propietario del COM; una terminal serie puede ocuparlo en exclusiva |

El firmware base no ofrece aquí un comando documentado para persistir otra
IP/MAC/puerto. No prometer que se cambia desde DiagTelnetWin. Si se precisa
un firmware personalizado, prepararlo y validarlo aparte, con copia del anterior.

## 7. Decisión ante el fallo

| Resultado reproducido | Siguiente paso |
|---|---|
| A falla | Resolver GPS solo: alimentación, GNSS, NMEA y Ethernet antes de integrar |
| B falla en una configuración que antes funcionaba | Recuperar su referencia y comparar switch/cableado/perfil; no culpar al GPS desconectado |
| A y B pasan; C falla | Revisar identidades, subred, rutas, switch y alimentación compartida; conservar ARP y evidencia del enlace |
| C pasa; D falla y no aparece la comunicación esperada en alguna dirección | Revisar inicialización, solicitud CP15→host, fuente GPS, perfil y secuencia; no es prueba de que el destino esté averiado |
| D0 permite usar CP15 con el GPS físicamente conectado, pero D1 no | Comparar lanzamiento/configuración y tráfico del applet; no atribuirlo sin más a colisión física o saturación |
| D abre ambos, pero uno no entrega lo que entregaba en A/B | Identificar flujo, cierres y consumo; comparar comandos/carga del cliente con la referencia |
| D recibe GGA, pero no muestra GPS o no inicializa el conjunto | Escalar con flujo real, perfil y logs de FWM/puente; no cambiar formato/fix sin requisito del fabricante |
| D pasa; falla al reconectar o durante E | Registrar secuencia exacta y recuperación; revisar cliente, enlace y transporte sin atribuir causa por anticipado |

Repetir primero el orden de arranque documentado de CP15, no invertirlo como
prueba inicial. Cualquier variante que proponga soporte se realizará con
el operador y quedará registrada; no aceptar como solución definitiva una
secuencia frágil sin documentarla y acordarla con el cliente.

## 8. Fase E: aceptación y puesta en servicio

Estos son mínimos propuestos para la visita, no una certificación ni tiempos
garantizados por Dynatest. Acordar requisitos de posición/HAS con el cliente.

- [ ] Direccionamiento, perfiles, versiones y cableado finales documentados;
  no quedan cambios temporales ni aplicaciones de prueba ocupando puertos.
- [ ] Tres arranques de la aplicación con GPS y controlador conectados:
  ambos detectados e inicialización terminada dentro del tiempo acordado.
- [ ] Al menos 15 minutos continuos con ambos en servicio, sin congelación,
  pérdida de controlador ni desaparición inesperada del GPS.
- [ ] El operador confirma posiciones plausibles y nuevas en el trabajo de
  prueba. No confundir una posición LOCKED intencionada con falta de datos.
- [ ] En zona segura y solo con autorización, comprobar movimiento, parada,
  promedio de unos 15 s según configuración, bloqueo y retorno a movimiento.
  Interpretar LED y montaje con el [manual de usuario](Manual_usuario_TCP-FWM-GPS.md).
- [ ] Si se exige HAS, confirmar en diagnóstico y esperar su convergencia;
  no declarar aceptación de HAS solo porque se recibe GGA o hay un fix de salida 4.
- [ ] Una desconexión/reconexión controlada **solo del Ethernet del GPS**,
  fuera de medida: documentar si FWM/puente recupera automáticamente o el
  paso manual necesario, y verificar que no quedan datos antiguos aparentando
  ser actuales. No desconectar el controlador durante una actuación.
- [ ] Reinicio controlado del conjunto según fabricante, únicamente si se
  autoriza; verificar que la configuración persiste y ambos vuelven a servicio.
  Si no se autoriza, dejar esta verificación como pendiente, no como superada.
- [ ] Operador realiza y confirma una prueba funcional de adquisición según
  el procedimiento del fabricante; guardar el registro de prueba acordado.
- [ ] Restaurar Wi-Fi/VPN y cualquier ajuste temporal autorizado; confirmar
  que la configuración final aprobada mantiene el funcionamiento.

No entregar como resuelto un equipo que solo funciona por separado.
Si una prueba obligatoria falla, dejarlo como **no aceptado / pendiente**.
Si no es seguro continuar, detener el ensayo y restituir la configuración
anterior con el cliente, sin improvisar una puesta en servicio.

## 9. Cierre de visita y parte de resultados

Cerrar captura, lectores y diagnóstico. Finalizar la transcripción PowerShell:

```powershell
Get-Date -Format o
ipconfig /all
route print -4
arp -a
Stop-Transcript
```

Conservar en la carpeta de la visita: hoja completada, configuración anterior
y final, fases A/B/C/D y aceptación, PCAP, logs de NMEA/diagnóstico, pantallas
y cambios realizados. Anotar cualquier fichero que falte y por qué.
Una captura corta durante el fallo puede ser más útil que otra larga sin él.

| Parte de visita | Completar |
|---|---|
| Fecha, técnico y operador presentes | ______ |
| Versiones y perfil final | ______ |
| A / B / C / D / E: pasa, falla o no realizada | ______ |
| Primera fase que falla y hora exacta | ______ |
| Síntoma y secuencia reproducible | ______ |
| Tiempo desde conexión hasta la inactividad y revisión probada | ______ |
| Causa confirmada / hipótesis aún pendiente | ______ |
| Cambio aplicado, valor anterior y nuevo | ______ |
| Evidencia antes/después y repetición superada | ______ |
| Tiempo de prueba estable / arranques correctos | ______ |
| Recuperación tras desconexión | ______ |
| HAS requerido y verificado | ______ |
| Resultado: aceptado / pendiente / no aceptado | ______ |
| Pendientes, responsable y siguiente actuación | ______ |
| Ubicación autorizada de evidencias y conformidad del cliente | ______ |

### Qué aporta la simulación previa

Separar el simulador usado por el usuario con 4.1 (anotar cuál en la hoja
de configuración) del siguiente banco host ejecutado durante la investigación.
No sumar sus resultados como si fueran una sesión con Compact15 real.

El 2026-12-03 se probaron tres instancias del sketch Rev.4.1 mediante un
adaptador host con IP, MAC y puertos externos distintos en Linux:
31 GGA por unidad en unos tres segundos, sin checksum erróneo ni posiciones
cruzadas, y tres diagnósticos correctos. La captura no mostró RST ni ventanas
cero. La ejecución está referenciada en la
[propuesta del banco multi-GPS](https://github.com/BrewGold/TCP-FWM-GPS/pull/52).

**No se ejecutó el programa FWM Windows ni un controlador Dynatest físico,
ni se reprodujo el comportamiento eléctrico/SPI del W5500.** Los puertos
externos se mapearon a los lógicos del sketch. Esta prueba no valida la
instalación del cliente ni descarta el fallo conjunto comunicado.
