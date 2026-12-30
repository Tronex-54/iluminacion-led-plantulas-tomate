# Iluminación LED con control automático para plántulas de tomate

Material complementario del trabajo de grado *Diseño e implementación de un prototipo de sistema de control automatizado de iluminación LED para la producción de plántulas de tomate liso (S. lycopersicum L.)* (Programa de Bioingeniería, Universidad El Bosque). Corresponde al Anexo B del documento.

El prototipo mide la luz con un sensor espectral AS7343, la regula con un lazo por banda de tolerancia en un ESP32 y sirve una página web propia para fijar el setpoint y descargar el registro.

## Contenido

| Carpeta | Qué contiene | Sección del documento |
|---|---|---|
| `firmware/` | Firmware de operación (C++, PlatformIO): lazo de control, servidor web, página de la interfaz y registro | Fases 2 y 3 |
| `calibracion/` | Programa de calibración del sensor, análisis en Python, tablas CIE y registros crudos de las corridas (`datos_crudos/`) | Fase 2 |
| `placa/` | Proyecto de KiCad de la placa de control, esquema en PDF y archivos de fabricación | Fase 1 |
| `cad/` | Archivos STL de las piezas impresas y figuras del modelo paramétrico | Fase 1 |
| `datos/` | CSV de la calibración, de la prueba del lazo, de la luz durante el ensayo y del crecimiento de cada plántula | Resultados |
| `video/` | Grabación de la prueba del lazo con el panel en funcionamiento | Respuesta del lazo cerrado |

## Compilar el firmware

1. Instalar PlatformIO.
2. Copiar `firmware/include/secrets.h.example` como `firmware/include/secrets.h` y cambiar las claves. Ese archivo está en `.gitignore`.
3. Compilar y cargar con `pio run -t upload` desde `firmware/`, con una placa ESP32 DevKit de 30 pines.

El manual de operación está en el Anexo A del documento.

## Licencia

Sin licencia definida. Mientras no se agregue una, todos los derechos quedan reservados.