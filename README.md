# Centralizador Proyecto Aura

Firmware para el nodo centralizador con pantalla táctil del Proyecto AURA. Desarrollado en **ESP-IDF v6.1** nativo para microcontroladores **ESP32-S3** (referencia de hardware: Waveshare ESP32-S3-Touch-LCD-7).

---

### 1. Inicializar el Entorno de ESP-IDF

En cada nueva terminal de trabajo, antes de ejecutar cualquier comando de `idf.py`, carga las variables de entorno de ESP-IDF:

```bash
. $HOME/.espressif/v6.1/esp-idf/export.sh
```

> *(o alternativamente: `source $HOME/esp/esp-idf/export.sh` según tu ruta de instalación)*

---

### 2. Seleccionar el Microcontrolador Destino (Target)

Configura el microcontrolador objetivo del proyecto (**ESP32-S3**):

```bash
idf.py set-target esp32s3
```

---

### 3. Configuración de Malla y Actuadores Locales (`main/config_local.h`)

Toda la configuración local del centralizador reside en `main/config_local.h` (**no se sube a Git**). Copia la plantilla versionada antes de compilar:

```bash
cp main/config_local.ejemplo.h main/config_local.h
```

Sin ese archivo el build se detiene con un `#error` que indica cómo crearlo.

#### Parámetros de Red ESP-MESH
Deben coincidir con los del Gateway y los Nodos Hoja:
- **`MESH_ID_BYTES`:** 6 bytes hexadecimales que identifican la malla local.
- **`MESH_AP_PASS`:** Clave WPA2 (mínimo 8 caracteres) para la comunicación inter-nodo.
- El **aula** no se configura en este archivo: la asigna el Gateway (`set_config {"aula": ...}`) y persiste en NVS.

#### Actuadores Locales y Expansores I2C (`AW9523B`)
El subsistema de control local está diseñado de forma genérica para accionar y monitorear **actuadores** (en este despliegue se utilizan relés con etapa biestable externa `74HC393N`, pero admite relés directos, contactores, válvulas u otros actuadores controlados por nivel o por pulso/flanco):

- **Expansores I2C soportados:** Hasta **4 módulos `AW9523B`** encadenados en el bus I2C externo de la pantalla (`GPIO8` SDA / `GPIO9` SCL) usando las direcciones libres `0x58`, `0x59`, `0x5A` y `0x5B` (hasta 64 pines I/O; las direcciones `0x20`–`0x27`, `0x30`–`0x3F` y `0x5D` están reservadas internamente por el `CH422G` y el táctil `GT911`). Si se conecta un único expansor, puede usarse `AW9523_ADDR_AUTO` para autodetectarlo. También pueden combinarse con GPIOs libres directos del `ESP32-S3` (`AURA_BUS_GPIO`).
- **Mapeo multipin (`AURA_ACTUADOR_PINS`):** Permite asociar uno o varios pines de salida (`AURA_PIN_OUTPUT`) y/o de lectura de estado real (`AURA_PIN_INPUT`) a cada actuador (`0 .. AURA_ACTUADORES_COUNT - 1`), usando los nombres impresos en la placa Waveshare (`AW9523_PA0..AW9523_PA7` para el Puerto 0 y `AW9523_PB0..AW9523_PB7` para el Puerto 1).
- **Modos de disparo y lectura:**
  - `AURA_TRIG_RISING_EDGE` *(por defecto)*: en salida emite un pulso positivo (`LOW -> HIGH -> LOW` de `AURA_ACTUADOR_PULSE_MS`); en entrada conmuta ante flanco de subida (`0 -> 1`).
  - `AURA_TRIG_FALLING_EDGE`: en salida emite un pulso negativo (`HIGH -> LOW -> HIGH`); en entrada conmuta ante flanco de bajada (`1 -> 0`).
  - `AURA_TRIG_ACTIVE_HIGH`: nivel alto activo (`1 = ON`, `0 = OFF`), ideal para leer en forma continua la realimentación de estado del circuito biestable.
  - `AURA_TRIG_ACTIVE_LOW`: nivel bajo activo (`0 = ON`, `1 = OFF`).

---

### 4. Compilación

Compila el firmware del proyecto:

```bash
idf.py build
```

---

### 5. Flasheo y Monitoreo Serie

Conecta el microcontrolador a tu computadora:

#### Flashear el firmware:

```bash
idf.py -p /dev/ttyACM0 flash
```

#### Abrir el monitor serie:

```bash
idf.py -p /dev/ttyACM0 monitor
```

#### Flashear y monitorear en un solo paso:

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

> **Tip**: Para salir del monitor serie, presiona `Ctrl + ]`.
