# A Holonomic Aim Robot for Tactical Shooters

## Introduction

This was an experimental side project during the development of a computer-vision-based aim assist that uses a microcontroller to emulate mouse input. However, instead of emulating a mouse digitally, this variant uses a holonomic robot that rotates a sphere below a mouse sensor to mechanically merge user input and artificial aim.

Digital mouse emulation or passthrough carries the risk of adding detectable anomalies to the packet sequence if an aim assist injects or modifies movement. Furthermore, even before considering movement manipulation, the entire HID protocol must be handled perfectly to avoid creating any detection vectors. A mechanical input method eliminates these hard detection vectors for any anti-cheat and is therefore, if deployed properly, extremely safe. Considering that mouse emulation and passthrough have become the standard in recent years, anti-cheat developers will have to move to peripherals using hardware attestation to verify integrity in the long term. This project was meant to explore the limits of functionality while remaining undetectable and cost-effective.

Published at the request of other developers, this repository contains a few of the programs required to design, build, and run the robot. The project is currently poorly documented, but further programs will be added over time.

## Showcase

### Videos

* [Concept Showcase](https://www.youtube.com/watch?v=2hl0x54Dg1I)
* [Gameplay: Counter Strike 2](https://www.youtube.com/watch?v=f129X0tjWPc)
* [Gameplay: Valorant](https://www.youtube.com/watch?v=Ots2m7rtzQE)
* [Aimlabs Benchmarks](https://www.youtube.com/watch?v=BjAJH5L91CE)

### Pictures

![Overview](media/photo_robot.jpg)
![Overview](media/photo_electronics.jpg)
![Overview](media/photo_variants.jpg)
![Model](media/cad.jpg)

## Dual System Cheating Methods and Motivation

With increasingly intrusive rootkit-based anti-cheats being used in recent years and the scenario of Microsoft locking down its kernel, developing and maintaining classic memory cheats has become annoying, risky, and unsustainable. If one finds a vulnerability, it will be fixed at some point, and the next cycle of the cat-and-mouse game begins, with working IOMMU enforcement being one of the recent hits. While memory-based cheats will always be the elegant option, computer-vision-based cheats have become very usable with the right hardware. What all types have in common, however, is that for aim assists and triggerbots, there has to be a way to merge user input and cheat actions into a single stream of data to return it to the game via mouse input. The computation of this is usually done on a second machine that is not exposed to the anti-cheat. Data is either transferred via UDP, capture cards, or DMA cards.

The most established recent methods for this are byte-wise emulation of a real mouse (often based on Arduino or Teensy, commercially sold as Kmbox) or passthrough with injection or change of mouse packets (mostly a mix of open-source and commercial products, MAKCU and Ferrum One). A few public projects have showcased hijacking the wireless communication of mice, but none with commonly used modern gaming mice of any reputable brand, as they use proprietary protocols. Some of these are detected, some are not - and if they currently appear undetected, there is no way to tell if they actually are or how long they will remain so.

A simple method for simulating mouse clicks is physically pulling mouse button circuits to GND using relays or transistors (a very simple example of this is the [Raspberry Pi Triggerbot](https://github.com/lehmenkuehler/camera-triggerbot)). Further, there have been discussions about hijacking mouse sensors or firmware, but there is no public proof of concept. Performing the intrusion before the mouse controller processes sensor information generally eliminates all hard detection vectors, as the anti-cheat sees the data stream of an original hardware device, as is the case with mouse passthrough if done perfectly. However, with all methods, there remains a risk of soft detections through heuristic analysis of mouse packets. Depending on how well this type of detection works - which nobody but the corporations behind data-collecting anti-cheats knows - and depending on how bad the epidemic gets, a possible solution would be to sign peripherals and abandon the standard HID protocol by collaborating with hardware manufacturers. This, together with some healthy paranoia on how detectable tampering with mouse packets actually is, was the original motivation for this project.

 
```
 +---------------------------------------------------------------------------------------------------+
 |                                                                                                   |
 |                                          Data Extraction                                          |
 |                                                                                                   |
 |  +---------------------------------------------------+      +----------------------------------+  |
 |  |                                                   |      |                                  |  |
 |  |               Computer-Vision-based               |      |           Memory-based           |  |
 |  |                                                   |      |                                  |  |
 |  |     Capture Card      UDP Stream      Camera      |      |         PCI Leech (DMA)          |  |
 |  |                                                   |      |                                  |  |
 |  +---------------------------------------------------+      +----------------------------------+  |
 |                                                                                                   |
 +---------------------------------------------------------------------------------------------------+
                    ^                                                             |                   
                    |                                                             |                   
                    |                                                             v                   
        +-----------------------+             +----------------+       +----------------------+       
        |                       |             |                |       |                      |       
        |      Computer 1       |             |  Mouse         |       |     Computer 2       |       
        |      Game System      |             |  Human Input   |       |     Cheat System     |       
        |                       |             |                |       |                      |       
        +-----------------------+             +----------------+       +----------------------+       
                    ^                                  |                          |                   
                    |                                  |                          |                   
                    |                                  v                          v                   
 +---------------------------------------------------------------------------------------------------+
 |                                                                                                   |
 |                            Response: Macros, Aim Assist and Triggerbot                            |
 |                                                                                                   |
 |  +---------------------------------------------------------------------------------------------+  |
 |  |                                                                                             |  |
 |  |                          Digital Emulation and Middleman Solutions                          |  |
 |  |                                                                                             |  |
 |  |            The intrusion is performed between mouse controller and game system,             |  |
 |  |            often using circuits based on ATmega32U4 or ESP32 chips: Boards like             |  |
 |  |                    Arduino, Teensy or custom and commercial solutions.                      |  |
 |  |                                                                                             |  |
 |  |    Wired HID Emulation        Wireless HID Emulation              HID Passthrough           |  |
 |  |       (comm. Kmbox)            2.4 GHz or BT Hijack         (comm. MAKCU or Ferrum One)     |  |
 |  |                                                                                             |  |
 |  +---------------------------------------------------------------------------------------------+  |
 |                                                                                                   |
 |  +---------------------------------------------------------------------------------------------+  |
 |  |                                                                                             |  |
 |  |                         Modified Peripherals and Physical Actuation                         |  |
 |  |                                                                                             |  |
 |  |          The intrusion is performed upstream of the mouse controller, bypassing             |  |
 |  |              hard detection long-term and providing immunity to a potential                 |  |
 |  |                   departure from the current standard HID protocol.                         |  |
 |  |                                                                                             |  |
 |  |       Custom Mouse             Mouse Sensor Hacking           Mouse Circuit Hijack          |  |
 |  |        or Firmware               (movement only)             via Relay or Transistor        |  |
 |  |        (backdoors)                                               (buttons only)             |  |
 |  |                                                                                             |  |
 |  |                                          Robotics                                           |  |
 |  |                                   Prometheus Sphere Drive                                   |  |
 |  |                                                                                             |  |
 |  +---------------------------------------------------------------------------------------------+  |
 +---------------------------------------------------------------------------------------------------+
```

## System Trade-offs

Only a small number of units were built for a few developers. They work well and reliably, close to electronic emulation. However, until current standard methods fail, the system remains a prototype and a side project. The robot requires periodic calibration and maintenance, and users currently require significant support.

The aim assist itself performs similarly to a digital one. However, and this is the most important limitation, the mouse copy doesn't feel like a direct mouse connection. While accurate, the 10–20 ms delay (depending on wheel and sphere materials) creates a sensation similar to additional mouse acceleration. Otherwise, given sufficient hardware specifications on both systems, it is a fully functional cheat.

Compared to electronic emulation, this mechanical approach presents some objective advantages and disadvantages.

### Disadvantages

1. Space-consuming.
2. Noisy (depends on desired eDPI, motor and driver configuration, rotor and sphere surface).
3. Vibration, if placed on the gaming desk (with > 5 N·cm motors - depends on configuration).
4. Particular feeling and delay (up to 20 ms) of the mouse copy, which is unproblematic for the aim assist, at least within human movement limits. Mechanical reconstruction of mouse input inherently yields a loss of some information.

### Advantages

1. Content of mouse packets: 
   No tampering with packets = no risk of breaking non-trivial patterns in the content of those packets.
	1. Enforcement of physical limitations (velocity, acceleration, jerk).
	2. Implementation of noise (sensor, humanization through the imperfection of a mechanical device).
	3. No risk of malformed HID input, inconsistent descriptor or feature handling, or tampering with further patterns in XY-reports.
2. Frequency of mouse packets (and its variance):
	1. During aim-critical situations (e.g., velocity zero-crossing).
	2. Overall anomalies that do not match original polling rate (and jitter).

## Information on the Provided Software

For now, this repository only contains Arduino firmware and some Python files helpful for replicating the build.

Eventually, calibration scripts, mechanical benchmarking, the YOLO training pipeline, and some other tools will be added here.

The main engine (C++) contains a capture card interface, inference, post-processing, target detection, tracking and triggering algorithms, inventory detection, controller interface, and overall configuration handling. It's currently used for mouse emulation and hardware-based triggerbots and therefore won't be published any time soon.