import math

# NWU to Engine matrix:
# x_eng = y_nwu
# y_eng = z_nwu
# z_eng = x_nwu
# M = [[0, 1, 0],
#      [0, 0, 1],
#      [1, 0, 0]]

# NWU quat: w, x, y, z
w = 0.9733
x = 0.0
y = 0.0
z = -0.2297 # rotation about NWU Z (up)

# In NWU:
theta = 2.0 * math.asin(z)
print("Angle in NWU about Z:", math.degrees(theta))

# In Engine:
# Since NWU Z is Engine Y,
# a rotation about NWU Z should be a rotation about Engine Y!
# In Engine: y is Up!
# If rotating about Engine Y:
# x_eng' = x_eng * cos(theta) + z_eng * sin(theta)
# z_eng' = -x_eng * sin(theta) + z_eng * cos(theta)
print("Rotation about Engine Y by:", math.degrees(theta))
