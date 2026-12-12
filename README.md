<!-- boardrepo-badge:v1 -->
[![View on BoardRepo](https://boardrepo.com/badge/github.svg?v=2)](https://boardrepo.com/b/81e46ca0-dc82-4b3f-96d2-4611112cff77?ref=github-readme)
<!-- /boardrepo-badge:v1 -->

# Arduino Nano Compatible Shield

## overview:
![zine](zine/zine.png)
This project is a custom Arduino Nano compatible robotics shield designed to simplify building a 2WD robot car with integrations of many sensors such as ir sensor, ultrasonic, mpu6050 and communication device as bluetooth       
The ultimate goal is to eliminate all those messy wirings , and solderings that we do while making simple 2wd cars packed with features in affordable range.    

## Features:
- U can drive 2 motors with this shield 
- u can integrate 3 ir sensors, 1 ultrasonic sensor, 1 mpu6050, 1 HC-05, and 2 servos

## How to use:
1. insert arduino nano
2. flash the nano with the firmware(change acocrding to your need)
3. connect all the sensors, motors, u need.
4. power the board and operate it

## firmware: Basic firmware written in .ino

## PCB :
### Schematic:
![schematic](Schematic/image.png)

### PCB:        
top layer:
![top](Schematic/top.png)       
bottom layer:       
![bottom](Schematic/bottom.png)     
F.silkscreen:       
![top-silkscreen](Schematic/f.silscreen.png)    
B.silkscreen:
![black-silkscreen](Schematic/b.silkscreen.png)
3d:
![3d-view](Schematic/3d-top.png)
![3d-view](Schematic/3d-back.png)

# Cost Breakdown:

# For the Shield
|item name| quantity | description | link |cost|
|---------|----------|-------------|------|----|
|PCB manufacturing(5)|1 |production/gerber.zip|from robu|950 rs (10.33 usd)
|male header x 40|1|for connectors | https://quartzcomponents.com/products/40-pin-break-away-headers-straight-male-headers| 7 rs|
female hedaersx40|2|for arduino nano & conectors| https://quartzcomponents.com/products/40-pin-straight-female-berg-strips| 10 rs|
l293d|1 | motor driver ic | https://quartzcomponents.com/products/l293d-motor-driver-ic| 19 rs|
buzzer|1|buzzzz|https://quartzcomponents.com/products/piezo-buzzer|13 rs|
2 pin screw terminal|3| for motor outputs and power inputs| https://quartzcomponents.com/products/2-pin-pcb-mount-terminal-block-screw-type?variant=37646366474424&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic?utm_source=google&utm_medium=FreeListings| rs 4|
l7805|1|voltage regulator| https://quartzcomponents.com/products/lm7805-5v-positive-regulator?variant=31898041942151&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic?utm_source=google&utm_medium=FreeListings| rs 8 
mini heatsink for l7805| 1| to absorb the heat of the l7805| https://quartzcomponents.com/products/22-15-10mm-black-aluminum-heat-sink-for-to-220-package-power-transistor-cooling?variant=45643070800106&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic?utm_source=google&utm_medium=FreeListings| rs 19|
led|1|for the status| https://quartzcomponents.com/products/red-5mm-led| rs 2
100 nf ceramic| 6| for decoupling | https://quartzcomponents.com/products/10000-pf-0-1uf-ceramic-capacitor?variant=31898110197895&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic?utm_source=google&utm_medium=FreeListings| rs 5
470 uF electrolytic| 2| for safety| https://quartzcomponents.com/products/470-%C2%B5f-25v-radial-electrolytic-capacitor-through-hole?variant=45660873916650&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic?utm_source=google&utm_medium=FreeListings| rs 5

# Assembly overview:
1. get all the parts listed in the BOMs including the chasis, pcb, modules etc.
2. solder them
3. now, start assembling the chasis using this guide:   
![guide](guide.png)
4. now, stick a servo on the front side above the castor wheel and put the ultrasonic mounting bracket on top of it and screw them.
5. now flash the code in `firmware/main.ino`
6. enjoy
## cart: 
![image](cart/robu.png)
![image](cart/quartz.png)
![image](cart/quartz1.png)

## Total(incl. of shipping, gst etc):
### rs 223(2.54 usd) + 950 rs(10.33 usd) = 1173 rs(12.77 usd)
.        
.
# For the 2wd car:

|Item name | quantity| link | price|
|----------|---------|------|------|
|2wd chasis car set|1|https://robocraze.com/products/2wd-two-wheel-drive-diy-kit-a-smart-robot-car-with-chassis?variant=40192705036441&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic|rs 289
|servo|1|https://robocraze.com/products/sg90-micro-servo-motor?variant=40192525238425| rs 109
|ir sensor| 3 | https://robocraze.com/products/ir-proximity-sensor-1?variant=40192623640729&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic| rs 29
|HC-05|1|https://robocraze.com/products/hc-05-bluetooth-module?variant=40193264189593&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic|rs 224
|HC-SR04|1|https://robocraze.com/products/hc-sr-04-ultrasonic-sensor?variant=40192340983961&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic|rs 74|
|hc-sr04 mounting bracket| 1 | https://robocraze.com/products/mounting-bracket-for-hc-sr04-ultrasonic-module?variant=43394849112288&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic| rs 20|
|mpu6050|1|https://robocraze.com/products/mpu-6050-triple-axis-accelerometer-gyroscope-module?variant=40192322011289&country=IN&currency=INR&utm_medium=product_sync&utm_source=google&utm_content=sag_organic&utm_campaign=sag_organic|rs 175|

## cart:
![alt text](cart/robocraze.png)

## Total = 852 rs for the 2wd car components

# Total(inclduing the pcb, components and shield):
## PCB - 950 rs
## Shield - 223 rs
## component = 852 rs
## Total = 2025 rs(22.01 usd)