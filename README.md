# Iluminación LED con control automático para plántulas de tomate

Material complementario del trabajo de grado *Diseño e implementación de un prototipo de sistema de control automatizado de iluminación LED para la producción de plántulas de tomate liso (S. lycopersicum L.)* (Programa de Bioingeniería, Universidad El Bosque). Corresponde al Anexo B del documento.

El prototipo mide la luz con un sensor espectral AS7343, la regula con un lazo por banda de tolerancia en un ESP32 y sirve una página web propia para fijar el setpoint y descargar el registro.

## Estructura

```
firmware/
  src/main.cpp                  Firmware de operación, versión posterior al registro del ensayo: añade el número de sesión y una fila de arranque con la causa del reinicio
  src/pagina.h                  Página web de la interfaz, incluida en el firmware
  include/secrets.h.example     Plantilla de las claves de red y de acceso (el archivo real no se publica)
  platformio.ini                Placa, bibliotecas y opciones de compilación

calibracion/
  programa/                     Programa que se cargó al ESP32 para calibrar el sensor frente al luxómetro
  analisis_calibracion.py       Cálculo de los ajustes, la validación y la incertidumbre
  k_factores.csv                Factores de conversión de iluminancia a PPFD por color
  cie/                          Tablas de la CIE usadas en esos factores
  resultados_finales/
    modelo_ppfd/                Constantes, ajuste, validación e incertidumbre del modelo del PPFD
    prueba_lazo/                Métricas de la prueba del lazo

placa/
  placa_led.kicad_pro/.sch/.pcb Proyecto de KiCad de la placa de control
  Tesis.kicad_sym               Símbolos propios del proyecto
  esquema.pdf                   Esquema eléctrico
  lista_materiales.csv          Componentes de la placa
  fabricacion/                  Cobre, contorno y taladros para fresar la placa, y una imagen del trazado

cad/stl/                        Una pieza impresa por archivo STL

datos/
  registro_luz.csv              Luz medida en M3 durante el ensayo, una fila por minuto
  ensayo_crecimiento.csv        Altura, diámetro y hojas de cada plántula por día
  fig_lazo.csv                  Respuesta del lazo en la prueba de cambios de setpoint y perturbación
  fig_calibracion_modelo_ppfd.csv   Puntos de ajuste y de validación del modelo del PPFD
  fig_calibracion_curvas_lux.csv    Curvas de iluminancia contra cuentas del sensor

video/PruebaLazo.mp4            Prueba de funcionamiento del sistema con el panel encendido
```