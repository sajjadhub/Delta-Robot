"""
Delta Robot IK/FK implementation (Python)
Usage: تعديل المعاملات الهندسية ثم تشغيل لاختبار النتيجة.
"""

import math

# Default geometry parameters (example) — عدّلها حسب التصميم الفعلي
# f: side of the base equilateral triangle
# e: side of the end effector equilateral triangle
# rf: length of upper arms (shoulder to elbow)
# re: length of forearms (elbow to wrist)

f = 130.0
e = 50.0
rf = 90.0
re = 250.0

sqrt3 = math.sqrt(3.0)
pi = math.pi
sin120 = sqrt3/2.0
cos120 = -0.5

def delta_calcAngleYZ(x0, y0, z0):
    # helper to calculate angle for one arm
    y1 = - (f/2.0) * 0.57735026919  # f/2 * tan(30deg)
    y0 -= (e/2.0) * 0.57735026919

    # shift coordinates
    a = (x0**2 + y0**2 + z0**2 + rf**2 - re**2 - y1**2)/(2*z0)
    b = (y1 - y0)/z0

    # discriminant
    d = rf**2*(b**2 + 1) - (a + b*y1)**2
    if d < 0:
        return None  # non-existing point
    yj = (y1 - a*b - math.sqrt(d))/(b**2 + 1)
    zj = a + b*yj
    theta = math.degrees(math.atan2(-zj, y1 - yj))
    return theta


def inverse_kinematics(x, y, z):
    # returns tuple of angles (deg) for motors 1,2,3 or None if impossible
    t1 = delta_calcAngleYZ(x, y, z)
    t2 = delta_calcAngleYZ(x*cos120 + y*sin120, y*cos120 - x*sin120, z)
    t3 = delta_calcAngleYZ(x*cos120 - y*sin120, y*cos120 + x*sin120, z)
    if t1 is None or t2 is None or t3 is None:
        return None
    return (t1, t2, t3)


def forward_kinematics(theta1, theta2, theta3):
    # Approximate forward kinematics via geometric solution (iterative methods are common)
    # For simplicity هذا مثال بدائي غير دقيق جداً. يُنصح بإستخدام مكتبة أو صيغة مفصّلة إذا دقّت الحركة مطلوبة.
    raise NotImplementedError("Forward kinematics not implemented in this placeholder")


if __name__ == '__main__':
    # اختبار بسيط
    test_points = [ (0, 0, -200), (10, 10, -180), (30, 0, -200) ]
    for p in test_points:
        sol = inverse_kinematics(*p)
        if sol is None:
            print(f"Point {p} is unreachable with current geometry")
        else:
            print(f"Point {p} -> angles (deg): {sol}")
