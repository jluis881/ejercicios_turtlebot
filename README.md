# Proyecto ROS - Control y Navegación de TurtleBot

## Descripción general

Este proyecto implementa diferentes comportamientos de navegación para un robot móvil TurtleBot utilizando ROS. Los ejercicios desarrollados permiten controlar movimientos básicos, crear servicios reutilizables de movimiento, realizar trayectorias geométricas, detectar obstáculos mediante sensores LiDAR y ejecutar una maniobra de estacionamiento automático.

El control del robot se realiza mediante mensajes `geometry_msgs/Twist` publicados en `/cmd_vel`, utilizando información de odometría (`/odom`) y sensores láser (`/scan`) para estimar la posición del robot y tomar decisiones de navegación.

---

# Requisitos

## Software

* ROS 1 (compatible con la versión utilizada en el laboratorio).
* Gazebo o entorno físico con TurtleBot.
* Paquetes ROS:

```
roscpp
geometry_msgs
nav_msgs
sensor_msgs
tf
ejercicios_turtlebot
```

---

# Estructura del proyecto

```
ejercicios_turtlebot/
│
├── src/
│   ├── ejercicio_0.cpp
│   ├── ejercicio_2.cpp
│   ├── ejercicio_4.cpp
│   ├── ejercicio_6.cpp
│   ├── ejercicio_7.cpp
│   ├── ejercicio_8.cpp
│   ├── ejercicio_9.cpp
│   ├── avanza_dist_server.cpp
│   └── gira_ang_server.cpp
│
├── srv/
│   ├── AvanzaDist.srv
│   └── GiraAng.srv
│
└── README.md
```

---

# Ejercicio 0 - Rotación angular

## Descripción

Este nodo permite girar el robot un ángulo determinado introducido por el usuario.

El ángulo objetivo se calcula a partir de la orientación inicial obtenida mediante odometría:

* Se obtiene el ángulo yaw actual.
* Se calcula el error angular.
* Se aplica un controlador proporcional.
* Se limita la velocidad angular máxima.

Entrada:

```
Ángulo de giro en grados sexagesimales
```

Salida:

```
Robot girado al ángulo solicitado.
```

---

# Ejercicio 2 - Avance por distancia

## Descripción

Permite desplazar el robot una distancia lineal determinada.

La distancia recorrida se obtiene mediante:

[
d=\sqrt{(x-x_0)^2+(y-y_0)^2}
]

donde:

* `(x0,y0)` es la posición inicial.
* `(x,y)` es la posición actual obtenida de `/odom`.

Se utiliza un controlador proporcional para ajustar la velocidad.

Entrada:

```
Distancia en metros
```

---

# Ejercicio 4 - Cliente de servicios

## Descripción

Este nodo permite controlar el robot mediante servicios ROS.

Opciones disponibles:

1. Avanzar una distancia.
2. Girar un ángulo.
3. Salir.

Los movimientos son ejecutados por:

* `avanza_dist_server`
* `gira_ang_server`

---

# Ejercicio 6 - Movimiento triangular

## Descripción

Realiza una trayectoria triangular utilizando los servicios anteriores.

El usuario introduce:

```
Longitud del lado del triángulo
```

El robot ejecuta:

```
Avanzar
Girar 120 grados
(repetir 3 veces)
```

---

# Ejercicio 7 - Generación de polígonos

## Descripción

Permite generar un polígono regular de n lados.

El ángulo de giro se calcula como:

[
\theta=\frac{360}{n}
]

El usuario introduce:

* Número de lados.
* Longitud del lado.

El robot ejecuta ciclos de:

```
Avance
Giro
```

hasta completar la figura.

---

# Ejercicio 8 - Detección de obstáculos y seguimiento de pared

## Descripción

Este nodo implementa navegación reactiva utilizando LiDAR.

Estados principales:

```
AVANZAR
    |
    v
GIRAR
    |
    v
SIGUE_PARED
```

Funcionamiento:

1. El robot avanza mientras no detecta obstáculos.
2. Cuando encuentra un obstáculo:

   * Detiene el movimiento.
   * Gira 90 grados.
   * Comienza seguimiento de pared izquierda.
3. Cuando detecta que ha superado el obstáculo:

   * Corrige la orientación.
   * Continúa avanzando.

El seguimiento utiliza tres medidas:

* Distancia izquierda superior.
* Distancia lateral.
* Distancia izquierda inferior.

---

# Ejercicio 9 - Estacionamiento automático

## Descripción

Implementa una máquina de estados para encontrar un espacio y estacionar automáticamente.

Estados principales:

```
INICIO
 |
AVANZAR
 |
DETECCIÓN DE ESPACIO
 |
GIROS DE AJUSTE
 |
ESTACIONAR
 |
DESESTACIONAR
```

El robot utiliza:

* LiDAR para detectar espacios disponibles.
* Odometría para controlar desplazamientos.
* Control proporcional para giros y avances.

---

# Servicios ROS

## avanza_dist_server

Servicio:

```
avanza_dist_server
```

Tipo:

```
ejercicios_turtlebot/AvanzaDist
```

Función:

Recibe una distancia y ejecuta un movimiento lineal.

---

## gira_ang_server

Servicio:

```
gira_ang_server
```

Tipo:

```
ejercicios_turtlebot/GiraAng
```

Función:

Recibe un ángulo y ejecuta una rotación.

---

# Sensores utilizados

## Odometría

Topic:

```
/odom
```

Permite obtener:

* Posición.
* Orientación.
* Desplazamiento realizado.

## LiDAR

Topic:

```
/scan
```

Utilizado para:

* Detección de obstáculos.
* Seguimiento de paredes.
* Detección de espacios de estacionamiento.

---

# Problemas encontrados

Durante las pruebas se observó que el tipo de superficie afecta directamente al comportamiento del robot.

La odometría depende del contacto entre las ruedas y el suelo, por lo que superficies con poca adherencia, irregulares o con poca información geométrica pueden producir:

* Deslizamiento de ruedas.
* Errores acumulativos de posición.
* Diferencias entre la trayectoria estimada y la trayectoria real.
* Errores durante giros y estacionamiento.

Además, una mala calidad de las lecturas del sensor LiDAR puede afectar la detección de obstáculos y espacios disponibles.

---

## Videos de demostración

### Ejercicio 8 - Detección y evasión de obstáculos

Demostración del comportamiento del robot evitando obstáculos mediante sensores láser.

- [Video en Gazebo (simulación)](https://drive.google.com/file/d/12Mita7i3JCLjHrU61WMfbzOwsc-9RB3I/view?usp=drive_link)
- [Video con robot real](https://drive.google.com/file/d/1owIBdstKSWCEVd17y_ucFUp2hV38s-KL/view?usp=drive_link)


### Ejercicio 9 - Estacionamiento autónomo

Demostración del algoritmo de estacionamiento autónomo utilizando información del entorno.

- [Video en Gazebo (simulación)](https://drive.google.com/file/d/1kr8UTI484Iw0rZ13UvbQRDrwgRX6tQaa/view?usp=drive_link)
- [Video con robot real](https://drive.google.com/file/d/1m9XzO7DGSwtR6gfYEtE4bNl-J0v5d64m/view?usp=drive_link)

---

# Conclusión

Los ejercicios implementan desde movimientos básicos hasta comportamientos autónomos más complejos. La combinación de odometría, LiDAR, control proporcional y máquinas de estados permite desarrollar algoritmos de navegación capaces de ejecutar trayectorias, evitar obstáculos y realizar maniobras de estacionamiento.
