import math

# EVERYTHING IN HERE HAS BEEN VERIFIED EXPERIMENTALLY

# This is a program to calculate parameters to determine
# physical dimensions, set up driver control and to test
# if specific configurations of the cheat align with what
# is humanly possible or required.

# Moving a mouse faster than 4 m/s is not realistic.
# That already considers peak velocity during a slide
# and without any real control or accuracy. A realistic
# ceiling could be around 3 m/s and even that would be
# just a physically realistic threshold in a real world
# gaming scenario.

# Factor that is a configuration value in the Prometheus
# Engine. It's the main scalar to adjust overall velocity.
fct = 1.0

# Wheel diameter (mm)
D_w = 40.0
# Sphere diameter (mm)
D_s = 56.0

# Maximum driver frequency (Hz)
f_max = 500_000
# Microsteps per revolution
n_step = 20_000

# Mouse DPI (the robot mouse)
dpi = 1600

# An isotropic ball drive allows identical translational gain in every
# horizontal direction. For three wheels placed 120 deg apart in the
# XY-plane, this requirement is met when the contact normals and the
# sphere centre form the vertices of a regular tetrahedron. The elevation
# angle phi of each contact point from the equator must therefore satisfy
#
#     sin(phi) = 1/sqrt(3)  ->  phi = asin(1/sqrt(3)) = 35.26 deg.

print("Angle offset from the equator to achieve isotropic system:")
phi = math.asin(1 / math.sqrt(3))
print("phi =", round(phi, 3), "(RAD)")
print("phi =", round(phi * 180.0 / math.pi, 2), "(DEG)\n")

# The diameter at which the three wheels contact the sphere and hence
# where the force application points lie is smaller than the actual
# sphere diameter. It can be visualized by looking at the contact in
# the XZ or YZ plane (the side) from between two wheels.

print("Ratio of sphere diameter to effective contact diameter:")
p = math.sqrt(1 - 0.25 * math.cos(phi) ** 2)
print("p =", round(p, 4), "\n")

# To obtain the required angular velocity of the wheels, the ratio
# of wheel diameter and effective sphere diameter is calculated.

print("Ratio of angular velocities between sphere and wheels (S/D):")
rw = D_w / (p * D_s)
print("rw =", round(rw, 3), "\n")

# Based on given values for driver frequency and microstepping settings
# the maximum revolutions per second are calculated for wheels and sphere.
# A factor is added to the equation to allow for scaling. This factor
# can be adjusted in the configuration of the cheat itself.

print("Maximum revolutions per second:")
n_w = fct * f_max / n_step
print("n_w =", round(n_w, 2), f"s^-1 ({int(n_w * 60)} RPM)")
n_s = n_w * rw
print("n_s =", round(n_s, 2), f"s^-1 ({int(n_s * 60)} RPM)\n")

# The maximum tangential velocity at the sphere top is the target
# value this program calculates. To achieve a human-like range
# of mouse velocities, it should be above 3 m/s, as explained in
# the introduction.

print("Maximum tangential velocity at the sphere top:")
v_s = n_s * D_s * math.pi / 1000.0
print("v_s =", round(v_s, 2), "m/s\n")

# Pixel velocity is a linear conversion of the sphere velocity.

print(f"Maximum pixel velocity at {dpi} DPI:")
v_px = dpi / 0.0254 * v_s
print("v_px =", int(v_px), "px/s\n")

# If a lower velocity is desired, reduce the maximum frequency in the
# firmware rather than just capping the factor in the configuration.

print("Maximum frequency to be set in the microcontroller firmware:")
print("f_mc =", round(f_max * fct / 1000, 1), "kHz\n")
