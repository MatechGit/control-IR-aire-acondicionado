## Control de aire acondicionado con ESP32
Video en YouTube: 

Proyecto de automatización que permite reemplazar el control remoto original de un aire acondicionado mediante un ESP32 y un emisor infrarrojo (IR).
El dispositivo captura, reproduce y transmite las señales infrarrojas del control original, permitiendo gestionar el aire acondicionado desde una interfaz web alojada directamente en el ESP32, accesible desde cualquier dispositivo conectado a la misma red WiFi.

## Características
- **Control por infrarrojos:** reproducción de los comandos del control remoto original mediante un LED IR.
- **Interfaz web:** control de encendido, temperatura, modo de funcionamiento, velocidad del ventilador, posición de la aleta y temporizador de apagado.
- **Persistencia de configuración:** almacenamiento de los últimos parámetros para recuperarlos después de un reinicio o corte de alimentación.
- **Modo de recuperación WiFi:** creación automática de un punto de acceso (Access Point) cuando no se puede establecer conexión con la red configurada.
- **Control físico:** posibilidad de ejecutar acciones mediante un botón integrado en el dispositivo.

## Funcionamiento
El control remoto original utiliza comunicación infrarroja para transmitir comandos al aire acondicionado. Para reproducirlos, se utilizó un receptor IR que permitió capturar las señales correspondientes a cada operación.
A partir de estas capturas, se analizaron las tramas infrarrojas con ayuda de herramientas de inteligencia artificial para identificar su estructura y generar los comandos desde el ESP32.
El sistema utiliza comunicación unidireccional: transmite órdenes al aire acondicionado, pero no recibe confirmación de su estado real. Por este motivo, la interfaz mantiene un estado estimado que puede actualizarse manualmente para corregir posibles diferencias.

## Arquitectura
El ESP32 funciona como unidad central del sistema, encargándose de:
- Procesar las acciones recibidas desde la interfaz web.
- Gestionar los parámetros de funcionamiento del aire acondicionado.
- Generar y transmitir las señales infrarrojas.
- Almacenar y recuperar la configuración.
- Administrar la conexión WiFi y el modo de recuperación.

## Contenido del repositorio
- Código fuente
- Circuito eléctrico
- Archivos SolidWork con los diseños utilizados e impresos en 3D
