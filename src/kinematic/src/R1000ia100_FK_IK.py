import numpy as np
from math import atan2, sqrt, sin, cos, pi,asin,acos,degrees
import time
from functools import reduce
# from build.Debug.Fanuc_Fk_Ik import safe_atan2,fix_small_value, xyzwpr_to_T, T_to_xyzrpy, forward_kinematics

np.set_printoptions(precision=128, suppress=True)

#数值稳定三角函数
EPS = 1e-6
def safe_atan2(y, x):
    """
    atan2 带小量保护，避免除零和不稳定
    """
    if abs(x) < EPS and abs(y) < EPS:
        return 0.0  # 或者你根据实际设为 None, 特殊处理
    return atan2(y, x)

def fix_small_value(x):
    if abs(x) < EPS:
        return 0.0
    if abs(x - 1.0) < EPS:
        return 1.0
    if abs(x + 1.0) < EPS:
        return -1.0
    return x

def xyzwpr_to_T(x, y, z, roll, pitch, yaw):
    """将位置 + RPY 欧拉角（角度）转换为 4x4 齐次变换矩阵"""

    # 计算sin,cos，数值修正
    cr = fix_small_value(cos(roll))
    sr = fix_small_value(sin(roll))
    cp = fix_small_value(cos(pitch))
    sp = fix_small_value(sin(pitch))
    cy = fix_small_value(cos(yaw))
    sy = fix_small_value(sin(yaw))

    # 注意：ZYX顺序
    R = np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr]
    ])

    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [x, y, z]
    return T

def T_to_xyzrpy(T, isdegrees=True):
    """齐次矩阵T 转换到 (x, y, z, roll, pitch, yaw)，数值稳定版"""
    if T.shape != (4,4):
        raise ValueError("Input T must be a 4x4 matrix")

    # 提取位置
    x,y,z = T[:3, 3]

    # 提取旋转矩阵
    R = T[0:3, 0:3]
    
    # 提取pitch
    sp = -fix_small_value(R[2, 0])  # 注意负号
    pitch = asin(sp)
    
    cp = cos(pitch)
    
    # 判断是否奇异
    if abs(cp) > EPS:
        # 正常情况
        roll = atan2(R[2,1], R[2,2])
        yaw =atan2(R[1,0], R[0,0])
    else:
        # 奇异情况（pitch接近±90度）
        roll = 0.0
        yaw = atan2(-R[0,1], R[1,1])
    
    if isdegrees:
        roll = degrees(roll)
        pitch = degrees(pitch)
        yaw = degrees(yaw)
    
    return [x, y, z, roll, pitch, yaw]

def inverse_kinematics(xyzwpr,tcp_offset = [0,0,0,0,0,0]):
    DH_params = {'d1':0,'a1':320,'alpha1':-pi/2,
                 'd2':0,'a2':870,'alpha2':pi,
                 'd3':0,'a3':225,'alpha3':-pi/2,
                 'd4':-1015,'a4':0,'alpha4':pi/2,
                 'd5':0,'a5':0,'alpha5':-pi/2,
                 'd6':-190,'a6':0,'alpha6':pi}
    Joints_limits = np.array([[-pi,pi],
                 [-pi/2,0.87*pi],
                 [-pi,pi],
                 [-2*pi,2*pi],
                 [-0.7*pi,0.7*pi],
                 [-2*pi,2*pi]])

    a1 = DH_params['a1']
    a2 = DH_params['a2']
    a3 = DH_params['a3']
    d4 = DH_params['d4']
    d6 = DH_params['d6']

    multi_solution = True
    FK_valid = True
    fanuc = True
    #多解
    multi_solution = True
    flip_rotate = True
    flip_wirst = True
    #=====================================================
    solutions = []
    T_tool = xyzwpr_to_T(*xyzwpr)
    T_tcp_offset = xyzwpr_to_T(*tcp_offset)

    T06 = T_tool @ np.linalg.inv(T_tcp_offset)

    # 末端位置和姿态
    px, py, pz = T06[:3, 3]
    R06 = T06[:3, :3]
    n,o,a = R06[:,0],R06[:,1],R06[:,2]

    theta1_tmp = safe_atan2((a[1]*d6 + py), (a[0]*d6 + px)) 
    theta1s = [theta1_tmp]
    if theta1_tmp < 0:
        theta1s.append(theta1_tmp + pi)
    elif theta1_tmp > 0:
        theta1s.append(theta1_tmp - pi)
    else:
        theta1s += [pi, -pi]
    #两组解
    theta1s = [theta for theta in theta1s if Joints_limits[0,0] <= theta <= Joints_limits[0,1]]

    for theta1 in theta1s:
        c1, s1 = fix_small_value(cos(theta1)), fix_small_value(sin(theta1))

        pm1 = np.array([px+a[0]*d6,py+a[1]*d6,-a1])
        xm1 = np.array([c1,s1,1])
        pm2 = np.array([0,0,-1])
        xm2 = np.array([0,0,pz+a[2]*d6])

        cm3 = (np.dot(pm1,xm1)**2+np.dot(pm2,xm2)**2 - a2**2 - a3**2 - d4**2)/(2*a2)
        if (a3**2 + d4**2) < cm3**2:
            print("No solution")
            continue
            
        #两组解
        sdelta = sqrt(a3**2 + d4**2 - cm3**2)
        angle1 = safe_atan2(sdelta, cm3)
        angle2 = safe_atan2(d4, a3)


        theta3s = [-angle1 - angle2, angle1 - angle2]
        # if -angle1 - angle2 < 0:
        #     theta3s.append(-angle1 - angle2 + pi)
        # elif -angle1 - angle2 > 0:
        #     theta3s.append(-angle1 - angle2 - pi)
        # else:
        #     theta3s += [pi, -pi]
        # if angle1 - angle2 < 0:
        #     theta3s.append(angle1 - angle2 + pi)
        # elif angle1 - angle2 > 0:
        #     theta3s.append(angle1 - angle2 - pi)
        # else:
        #     theta3s += [pi, -pi]
        theta3s = list(set(theta3s))
        theta3s = [theta for theta in theta3s if Joints_limits[2,0] <= theta <= Joints_limits[2,1]]

        for theta3 in theta3s:
            c3, s3 = fix_small_value(cos(theta3)), fix_small_value(sin(theta3))

            hm1 = d4*c3 + a3*s3
            hm2 = a3*c3 - d4*s3 + a2
            
            theta2_tmp = safe_atan2( (hm1*np.dot(pm2,xm2) - hm2*np.dot(pm1,xm1)),(hm2*np.dot(pm2,xm2) + hm1*np.dot(pm1,xm1)))

            theta2s =  [theta2_tmp]
            if theta2_tmp < 0:
                theta2s.append(theta2_tmp + pi)
            elif theta2_tmp > 0:
                theta2s.append(theta2_tmp - pi)
            else:
                theta2s += [pi, -pi]
            theta2s = list(set(theta2s))
            theta2s = [theta for theta in theta2s if Joints_limits[1,0] <= theta <= Joints_limits[1,1]]

            for theta2 in theta2s:
                c23,s23 = fix_small_value(cos(theta2-theta3)),fix_small_value(sin(theta2-theta3))
                zl = np.array([c1*c23,s1*c23,-s23])
                
                theta6_tmp = safe_atan2(np.dot(zl,o),np.dot(zl,n))
                theta6s = [theta6_tmp]
                if theta6_tmp < 0:
                    theta6s.append(theta6_tmp + pi)
                elif theta6_tmp > 0:
                    theta6s.append(theta6_tmp - pi)
                else:
                    theta6s += [pi, -pi]
                theta6s = list(set(theta6s))
                theta6s = [theta for theta in theta6s if Joints_limits[5,0] <= theta <= Joints_limits[5,1]]

                for theta6 in theta6s:
                    c6,s6 = fix_small_value(cos(theta6)), fix_small_value(sin(theta6))
                    hn1 = np.array([s1,-c1,0])
                    hn2 = np.array([c1*s23,s1*s23,c23])
                    hn3 = -o*c6 + n*s6

                    q4 =  -np.dot(hn2,hn3)
                    p4 = np.dot(hn1,hn3)
                    if abs(p4**2+q4**2 - 1) < 1e-3:
                            angle3 = 0
                    elif p4**2+q4**2 - 1 < 1e-3:
                            print('No solution!')
                            continue
                    else:
                        sdelta2 = sqrt(p4**2+q4**2-1)
                        angle3 = safe_atan2(sdelta2,1)
    
                    angle4 = safe_atan2(q4,p4)
                    theta4s = [-angle3 - angle4, angle3 - angle4]
                    # if -angle3 - angle4 < 0:
                    #     theta4s.append(-angle3 - angle4 + pi)
                    # elif -angle3 - angle4 > 0:
                    #     theta4s.append(-angle3 - angle4 - pi)
                    # else:
                    #     theta4s += [pi, -pi]
                    # if angle3 - angle4 < 0:
                    #     theta4s.append(angle3 - angle4 + pi)
                    # elif angle3 - angle4 > 0:
                    #     theta4s.append(angle3 - angle4 - pi)
                    # else:
                    #     theta4s += [pi, -pi]
                    theta4s = list(set(theta4s))
                    theta4s = [theta for theta in theta4s if Joints_limits[3,0] <= theta <= Joints_limits[3,1]]

                    for theta4 in theta4s:
                        q5 =  np.dot(zl,o)*s6+np.dot(zl,n)*c6
                        p5 = np.dot(zl,a)
                        
                        if abs(p5**2+q5**2 - 1) < 1e-3:
                            angle5 = 0
                        elif p5**2+q5**2 - 1 < 1e-3:
                            print('No solution!')
                            continue
                        else:
                            sdelta3 = sqrt(p5**2+q5**2 - 1)
                            angle5 = safe_atan2(sdelta3,1)
                            
                        
                        angle6 = safe_atan2(q5,p5)

                        theta5s = [ -angle5 + angle6, +angle5 + angle6]
                        # if -angle5 + angle6 < 0:
                        #     theta5s.append(-angle5 + angle6 + pi)
                        # elif -angle5 + angle6 > 0:
                        #     theta5s.append(-angle5 + angle6 - pi)
                        # else:
                        #     theta5s += [pi, -pi]
                        # if angle5 + angle6 < 0:
                        #     theta5s.append(angle5 + angle6 + pi)
                        # elif angle5 + angle6 > 0:
                        #     theta5s.append(angle5 + angle6 - pi)
                        # else:
                        #     theta5s += [pi, -pi]
                        theta5s = list(set(theta5s))
                        theta5s = [theta for theta in theta5s if Joints_limits[4,0] <= theta <= Joints_limits[4,1]]
                        for theta5 in theta5s:
                            solutions.append([theta1,theta2,theta3,theta4,theta5,(theta6+2*pi)%(2*pi)-pi])
    #=============================================================================================================================
    if len(solutions)>0:
        _,indx = np.unique(np.round(np.array(solutions),8),axis=0,return_index=True)
        solutions = np.array(solutions)[indx]

        if FK_valid:
            new_solutions = []
            for sol in solutions:
                Tk_res = forward_kinematics(sol,wpr=False,tcp_offset=tcp_offset)
                pos_err = np.linalg.norm(np.array(T_tool)[:3,3] - np.array(Tk_res)[:3,3])
                wpr_err = np.linalg.norm(np.array(T_tool)[:3,:3] - np.array(Tk_res)[:3,:3])
                if abs(pos_err) < 10 and wpr_err < 10:
                    new_solutions.append(sol)
        else:
            new_solutions = np.array(solutions).tolist().copy()

        
        if multi_solution:
            #翻腕解 
            if flip_wirst:
                for sol in new_solutions.copy():
                    sol_new = sol.copy()
                    sol_new[5] += pi
                    sol_new[4] = -sol_new[4]
                    sol_new[3] -= pi
                    if sol_new[5]>Joints_limits[5,0] and sol_new[5]<Joints_limits[5,1] and \
                    sol_new[4]>Joints_limits[4,0] and sol_new[4]<Joints_limits[4,1] and \
                    sol_new[3]>Joints_limits[3,0] and sol_new[3]<Joints_limits[3,1]:\
                        new_solutions.append(sol_new)

                    sol_new = sol.copy()
                    sol_new[5] -= pi
                    sol_new[4] = -sol_new[4]
                    sol_new[3] += pi
                    if sol_new[5]>Joints_limits[5,0] and sol_new[5]<Joints_limits[5,1] and \
                    sol_new[4]>Joints_limits[4,0] and sol_new[4]<Joints_limits[4,1] and \
                    sol_new[3]>Joints_limits[3,0] and sol_new[3]<Joints_limits[3,1]:\
                        new_solutions.append(sol_new)
            
            #翻转解
            if flip_rotate:
                for sol in new_solutions.copy():
                    if 0 < sol[3] < 2 * pi:
                        sol_new = sol.copy()
                        sol_new[3] -= 2*pi
                        new_solutions.append(sol_new)
                    if -2* pi < sol[3] < 0:
                        sol_new = sol.copy()
                        sol_new[3] += 2*pi
                        new_solutions.append(sol_new)

                for sol in new_solutions.copy():
                    if 0 < sol[5] < 2* pi:
                        sol_new = sol.copy()
                        sol_new[5] -= 2*pi
                        new_solutions.append(sol_new)
                    if -2*pi < sol[5] < 0:
                        sol_new = sol.copy()
                        sol_new[5] += 2*pi
                        new_solutions.append(sol_new)

        new_solutions.sort(key = lambda x : (x[0], x[1],x[2],x[3],x[4],x[5]))
        _,indx = np.unique(np.round(np.array(new_solutions),0),axis=0,return_index=True)
        new_solutions = np.array(new_solutions)[indx]
        
        if fanuc:
           new_solutions[:,2] -= new_solutions[:,1] 
        if len(new_solutions)<=0:
            print("No solution!")
            return []
    else:
        print("No solution!")
        return []

    return new_solutions.tolist()

# 计算DH变换矩阵时，确保使用高精度浮点数
def dh_transform(d, a, alpha, theta):
    """根据DH参数计算单个关节的变换矩阵"""
    d = np.float64(d)
    a = np.float64(a)
    alpha = np.float64(alpha)
    theta = np.float64(theta)

    ct, st = fix_small_value(cos(theta)), fix_small_value(sin(theta))
    ca, sa = fix_small_value(cos(alpha)), fix_small_value(sin(alpha))
    
    return np.array([
            [ct, -st*ca,  st*sa, a*ct],
            [st,  ct*ca, -ct*sa, a*st],
            [0,     sa,     ca,    d],
            [0,      0,      0,    1]
    ], dtype=np.float64)  # 确保返回的矩阵是float64

def forward_kinematics(Injoints,wpr=True, tcp_offset = [0,0,0,0,0,0]):
    """返回齐次变换矩阵列表 [T01, T02, ..., T06]"""

    DH_params = {'d1':0,'a1':320,'alpha1':-pi/2,
                 'd2':0,'a2':870,'alpha2':pi,
                 'd3':0,'a3':225,'alpha3':-pi/2,
                 'd4':-1015,'a4':0,'alpha4':pi/2,
                 'd5':0,'a5':0,'alpha5':-pi/2,
                 'd6':-190,'a6':0,'alpha6':pi}
    
    T = np.eye(4, dtype=np.float64)
    matrices = [T]
    joints = Injoints.copy()
    joints[1] -= pi/2
    for i in range(6):
        th = joints[i]
        d, a, alpha = DH_params[f'd{i+1}'], DH_params[f'a{i+1}'], DH_params[f'alpha{i+1}']
        matrices.append(dh_transform(d, a, alpha, th)) 
    
    matrices.append(xyzwpr_to_T(*tcp_offset))
    T = reduce(np.matmul, matrices)

    if wpr:
        return T_to_xyzrpy(T)
    else:
        return T



if __name__ == '__main__':
    
    tcp_offset = [0, 0, 0,0,0,0]
    joints = np.deg2rad([0,0,0,0,0,0])
    xyzwpr = [1524.9991018267267, -0.0012640474136247728, 1095.0003356895543, 0.0, -90.0, -180.0]
    
    tcp_offset = [0, 0, 454,0,0,0]
    joints = np.deg2rad([-179.990,16.409,10.836,-1.413,-101.360,99.342])
    xyzwpr = [-1514.445,-15.833,602.593,-179.713,-1.453,-80.380]

    # joints = np.deg2rad([-179.215,10.903,-19.367,-1.468,-70.119,-80.066])
    # xyzwpr = [-1522.3673897379037, -36.37507256577422, 86.18492280075185, -179.26055834751702, 1.2764936989389, 100.23411276931726]

    # joints = np.deg2rad([-162.923,-21.904,-0.571,-16.560,-73.410,53.121])
    # xyzwpr = [-1086.449,-517.787,428.663,177.5,-22.735,-111.831]

    # joints = np.deg2rad([-107.089,-7.508,2.949,-13.147,-74.141,41.715])
    # xyzwpr = [-281.191,-1394.111,546.071,177.5,-22.735,-66.376]

    # joints = np.deg2rad([-6.095,-7.508,-15.344,-13.147,22.310,100.996])
    # xyzwpr = [1865.688,-255.131,882.877,83.584,-1.745,79.117]

    # joints = np.deg2rad([29.302,2.392,-13.789,-13.147,38.018,100.996])
    # xyzwpr = [1771.237,890.603,1100.025,66.726,-2.678,111.684]

    joints = np.deg2rad([39.100,13.774,-18.714,-182.060,71.617,6.766])
    xyzwpr = [1194.514,999.053,88.806,178.002,-0.110,-134.788]


    joints[2] += joints[1]
    xyzwpr[3:] = np.deg2rad(xyzwpr[3:]).tolist()
    
    xyzwpr1 = forward_kinematics(joints,tcp_offset=tcp_offset)
    # xyzwpr1[3:] = np.rad2deg(xyzwpr1[3:]).tolist()
    # xyzwpr1[:3] = (np.array(xyzwpr1)[:3]-np.random.randn(3,)*0.001).tolist()
    print("xyzwpr, ", xyzwpr1) 

    starttime = time.time()
    solutions = inverse_kinematics(xyzwpr,tcp_offset=tcp_offset)
    endtime = time.time()
    print("求解时间：",endtime-starttime)
    print("解的数量：",len(solutions))
    
    # 验证输出
    for i, sol in enumerate(solutions):
        sol[2] += sol[1]
        T_fk = forward_kinematics(sol,wpr=False,tcp_offset=tcp_offset)
        sol[2] -= sol[1]
        Tk_res = forward_kinematics(joints,wpr=False,tcp_offset=tcp_offset)
        pos_err = np.linalg.norm(np.array(T_fk)[:3,3] - np.array(Tk_res)[:3,3])
        wpr_err = np.sum (np.array(T_fk)[:3,:3] - np.array(Tk_res)[:3,:3])
        print(f"解 {i+1}: {[round(np.degrees(a), 9) for a in sol]}，位置误差 = {pos_err:.4f} mm, wpr = {wpr_err:.4f}")

