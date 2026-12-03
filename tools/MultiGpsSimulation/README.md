# Varios GPS FWM: simulacion y captura TCP

Banco **Linux**, sin dependencias Python externas. Incluye el sketch actual
`RS232-RWM-GPS_V4-1.ino` y sus dos transportes, no una reimplementacion de GGA.
No modifica el firmware de las placas, la LAN, las interfaces ni las rutas del
host: crea namespaces de red privados y los destruye al terminar.

## Prueba principal: IP, MAC y puertos diferentes

Requiere `python3`, `g++`, `ip` y `nsenter`/`unshare` (iproute2/util-linux),
root, namespaces y capacidades NET_ADMIN/NET_RAW **efectivas**, no solo declaradas.
Ejecutar en un equipo de laboratorio Linux con soporte de bridge/veth:

```sh
sudo python3 tools/MultiGpsSimulation/run.py \
  --case different-ports --output /tmp/fwm-multi-gps
```

| GPS | IP simulada | MAC simulada | NMEA | Diagnostico |
|---|---|---|---|---|
| 1 | 192.0.2.11 | 02:00:00:00:00:0b | 15919 | 15920 |
| 2 | 192.0.2.12 | 02:00:00:00:00:0c | 15929 | 15930 |
| 3 | 192.0.2.13 | 02:00:00:00:00:0d | 15939 | 15940 |

El PC virtual es `192.0.2.1`. Estas direcciones de documentacion solo se usan
en la red aislada. Cada GPS tiene su propio namespace, veth, MAC y proceso.
Se abren simultaneamente tres lectores NMEA y tres sesiones `status`.
Cada receptor inyecta una latitud diferente para detectar cruces entre unidades.

El adaptador conecta sockets Linux con los registros W5500 simulados existentes:
aceptacion/cierre, RX de comandos y TX pasan por el transporte real Rev.4.1.
Se ejercitan `initializeEthernet(false)`, `readGNSS`, `serviceTCPClients`,
`transmitGCGGA` y COM2 simulado, no el arranque ni el `loop` completos.
Los puertos externos distintos se **mapean** a los puertos logicos 15919/15920
del firmware; las IP/MAC son de Linux, no registros fisicos W5500.
No se prueba DHCP. `SEND_OK` significa que Linux acepto los bytes, **no**
ACK del receptor remoto ni procesamiento de FWM. No permite validar tiempos
SPI, retransmisiones W5500, backpressure fisico, IMU ni RS232 real.

Salida:

- `different-ports.pcap`: Ethernet, ARP y TCP reales del PC virtual para Wireshark.
- `different-ports.json`: conexiones, tramas, checksum, identidad del GPS,
  intervalos observados por el lector, respuesta `status`, contadores de captura,
  rutas, vecinos y estadisticas de interfaces.
- `different-ports-gps*.log`: errores de cada proceso.

La prueba exige al menos 15 GGA completas por GPS durante tres segundos,
checksum correcto, coordenadas de la unidad esperada y `status` completo en las
tres sesiones. Exige tambien captura ARP/TCP no vacia. Los intervalos se miden
en recepcion de usuario y pueden agruparse por TCP; no son tiempos de la placa.
Los errores abortan con codigo no cero; los fallos de red no se dan por exitos.

Sin `--case`, ejecuta ademas `unique` (IP/MAC distintas, mismos puertos),
`duplicate-mac` (solo MAC repetida) y `duplicate-ip` (solo IP repetida).
Los casos de colision **registran** resultados: su efecto depende de ARP y del
aprendizaje de la MAC en el bridge, no se fuerza un resultado negativo.
Una IP distinta permite reutilizar un puerto; cambiar el puerto no elimina
una colision de IP/MAC.

## Comprobacion limitada sin red virtual

```sh
python3 tools/MultiGpsSimulation/run.py \
  --local-test --output /tmp/fwm-multi-gps-local
```

No requiere root. Usa tres procesos con **la misma** IP `127.0.0.1`, seis
puertos libres y receptores simultaneos. Verifica el adaptador y la separacion
de datos, pero **no prueba MAC/IP distintas ni genera PCAP**. El JSON lo marca
explicitamente con `tests_distinct_ip_mac: false`.

## Resultado de esta investigacion (2026-12-03)

Base: `main`, commit `41577f9`, Rev.4.1 FWM.

La comprobacion localhost obtuvo 31, 30 y 30 GGA, respectivamente, con
**cero checksum incorrectos y cero posiciones de otra unidad**; las tres
sesiones `status` respondieron. Intervalos medios: 100.09, 100.21 y 100.10 ms.
La suite host existente `TcpFwmRev41Test.cpp` tambien paso con ASan/UBSan.

**La prueba solicitada con IP/MAC/puertos distintos sigue pendiente de
ejecucion en un Linux con red virtual funcional.** Este entorno permite crear
namespaces/veth y asignar identidades, pero las conexiones expiran sin emitir
ARP/TCP: captura vacia, contadores TX/RX a cero y vecinos vacios. Incluso
`127.0.0.11` no respondio, mientras `127.0.0.1` si. Por tanto no hay evidencia
de un fallo del firmware en ese escenario ni una captura TCP valida que analizar.
El script se detuvo con error, sin convertir ese resultado en un exito.

### Ejecucion en GitHub Actions

El workflow **Multi-GPS TCP simulation** ejecuta el escenario `different-ports`
en un runner Ubuntu 24.04 al actualizar una PR que afecte al banco o a sus
dependencias. Tambien admite ejecucion manual cuando el workflow este en la
rama por defecto. Tiene permisos de solo lectura y un limite de cinco minutos.
El artefacto `multi-gps-different-identities` conserva PCAP, JSON y logs durante
siete dias, incluso si falla la prueba. El runner no ejecuta FWM Windows ni
prueba hardware fisico; se mantienen los limites del adaptador descritos arriba.

## Como separar red, firmware y FWM en el banco real

El firmware conserva la MAC fija `de:ad:be:ef:fe:ed`, IP de respaldo
`192.168.1.22` y puertos 15919/15920. Una segunda placa con el mismo binario
no recibe automaticamente otra MAC; sin DHCP tampoco otra IP de respaldo.
Es un riesgo independiente: **si ya se han asignado identidades diferentes,
no explica por si solo que falle la segunda unidad**. Esta herramienta no
aplica ni persiste identidades en las placas.

Con las placas reales, verificar y anotar primero las IP/MAC/puertos efectivos
en cada unidad. En el PC Windows, abrir una captura Wireshark en la interfaz
Ethernet correspondiente y comprobar ambos GPS con lectores TCP independientes
antes de abrir FWM. Repetir con FWM solo, sin otros lectores, para no agotar
las cuotas de cada placa (cuatro NMEA y un diagnostico).

Filtro de ejemplo, ajustando a las direcciones **reales**, no a las virtuales:

```text
arp || (tcp && (ip.addr == 192.168.1.22 || ip.addr == 192.168.1.23))
```

Usar Follow TCP Stream por conexion; TCP puede fragmentar o agrupar GGA,
asi que no equiparar un paquete con una sentencia. Revisar SYN/SYN-ACK/ACK,
destinos/puertos elegidos por FWM, GPGGA con checksum/CRLF, FIN/RST,
retransmisiones y ventanas cero. Un checksum TCP marcado incorrecto en una
captura local puede ser offload: no confundirlo con checksum NMEA.

Si dos lectores independientes reciben ambas unidades pero FWM no abre una
segunda conexion, investigar la configuracion/capacidad de FWM o su puente
TCP/COM. Si FWM abre ambas y ambas reciben GGA, investigar su consumo/parsing.
Si falta SYN-ACK o aparecen cortes, seguir red/servidor y correlacionar con
`status`. Estas son ramas de diagnostico, **no una causa confirmada**.
No se dispone aqui de FWM Windows ni de W5500 fisicos para decidir entre ellas.
