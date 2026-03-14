# LEGO EV3 large motor speed control loop [STM32L432KC]
The part number is [45502](https://www.brickowl.com/catalog/lego-ev3-large-servo-motor-set-45502). It's kind of a sentimental journey. I still use EV3 from time to time to engage with younger audience. My favorite robot is [MindCub3r](https://mindcuber.com/mindcub3r/mindcub3r.html). It is then high time we reverse engineered the EV3 large motor. And frankly speaking there is nothing to be reverse engineered there because its creators provided us with the official documentation. Thank you, LEGO engineers!

![LEGO EV3 large motor speed control loop in action](/Assets/Images/lego_ev3_large_motor_in_action.jpg)
![LEGO EV3 large motor speed control loop (serial plotter)](/Assets/Images/lego_ev3_large_motor_serial_plotter.jpg)

> [!TIP]
> Note the two 3.3k resistors - they are there to protect the two [Schmitt triggers](https://www.nexperia.com/product/74HC2G14GW) by forming high-impedance (hi-Z) outputs. Not all logic level shifters can handle that. Choose your wisely or use STM32 FT GPIOs.

![LEGO EV3 large motor hardware schematics](/Assets/Images/lego_ev3_large_motor_schematics.PNG)
![STM32L432KC FT encoder pins](/Assets/Images/stm32l432kc_ft_encoder_pins.PNG)

# Missing files?
Don't worry :slightly_smiling_face: Just log in to MyST and hit Alt-K to generate /Drivers/CMCIS/ and /Drivers/STM32L4xx_HAL_Driver/ based on the .ioc file. After a couple of seconds your project will be ready for building.

# Readings
* [EV3 Hardware Developer Kit](https://education.lego.com/en-us/product-resources/mindstorms-ev3/downloads/developer-kits/#ev3-hardware-developer-kit) (LEGO MINDSTORMS Education EV3)
* [STM32L432KC datascheet](https://www.st.com/resource/en/datasheet/stm32l432kc.pdf) (STMicroelectronics)

# What next?
Add a proportional (P) position control loop.

# Call to action
Create your own [home laboratory/workshop/garage](http://ufnalski.edu.pl/control_engineering_for_hobbyists/2025_dzien_popularyzacji_matematyki/Dzien_Popularyzacji_Matematyki_2025.pdf)! Get inspired by [ControllersTech](https://www.youtube.com/@ControllersTech), [DroneBot Workshop](https://www.youtube.com/@Dronebotworkshop), [Andreas Spiess](https://www.youtube.com/@AndreasSpiess), [GreatScott!](https://www.youtube.com/@greatscottlab), [bitluni's lab](https://www.youtube.com/@bitluni), [ElectroBOOM](https://www.youtube.com/@ElectroBOOM), [Phil's Lab](https://www.youtube.com/@PhilsLab), [atomic14](https://www.youtube.com/@atomic14), [That Project](https://www.youtube.com/@ThatProject), [Paul McWhorter](https://www.youtube.com/@paulmcwhorter), [Max Imagination](https://www.youtube.com/@MaxImagination), [Nikodem Bartnik](https://www.youtube.com/@nikodembartnik), [Stuff Made Here](https://www.youtube.com/@StuffMadeHere), [Mario's Ideas](https://www.youtube.com/@marios_ideas), [Aaed Musa](https://www.aaedmusa.com/), [Haase Industries](https://www.youtube.com/@h1tec), and many other professional hobbyists sharing their awesome projects and tutorials! Shout-out/kudos to all of them! Promote [README-driven learning](http://ufnalski.edu.pl/proceedings/sene2025/Ufnalski_PE_formatted_SENE_2025.pdf) :sunglasses:

> [!WARNING]
> LEGO EV3 large motors - do try them with DIY control hardware :grey_exclamation:

220+ challenges to start from: [Control Engineering for Hobbyists at the Warsaw University of Technology](http://ufnalski.edu.pl/control_engineering_for_hobbyists/Control_Engineering_for_Hobbyists_list_of_challenges.pdf).

Stay tuned!
