import numpy as np
from math import pi, sin, cos, atan2, sqrt, acos

class Robot6DOF:
    def __init__(self, L1: float = 0.123, L2: float = 0.285, L3: float = 0.100, 
                 L4: float = 0.150, L5: float = 0.051, L6: float = 0.040):
        self.L1 = L1
        self.L2 = L2
        self.L3 = L3
        self.L4 = L4
        self.L5 = L5
        self.L6 = L6
        
        # Parámetros DH calculados
        self.d4 = L3 + L4  # l3 + l4 de la tabla
        self.d6 = L5 + L6  # l5 + l6 de la tabla
    
    def dh_matrix(self, theta, d, a, alpha):
        """Matriz de transformación DH"""
        ct = cos(theta)
        st = sin(theta)
        ca = cos(alpha)
        sa = sin(alpha)
        
        return np.array([
            [ct, -st*ca, st*sa, a*ct],
            [st, ct*ca, -ct*sa, a*st],
            [0, sa, ca, d],
            [0, 0, 0, 1]
        ])
    
    def forward_kinematics(self, q):
        """Cinemática directa para verificación"""
        # Ajustar según tabla DH
        theta1 = q[0]
        theta2 = q[1]
        theta3 = q[2] + pi/2
        theta4 = q[3]
        theta5 = q[4] + pi/2
        theta6 = q[5]
        
        T01 = self.dh_matrix(theta1, self.L1, 0, pi/2)
        T12 = self.dh_matrix(theta2, 0, self.L2, 0)
        T23 = self.dh_matrix(theta3, 0, 0, -pi/2)
        T34 = self.dh_matrix(theta4, self.d4, 0, pi/2)
        T45 = self.dh_matrix(theta5, 0, 0, pi/2)
        T56 = self.dh_matrix(theta6, self.d6, 0, 0)
        
        T06 = T01 @ T12 @ T23 @ T34 @ T45 @ T56
        return T06
    
    def inverse_kinematics(self, T_target, config='right_above'):
        """
        Cinemática inversa
        config: 'right_above', 'right_below', 'left_above', 'left_below'
        """
        # Extraer posición y orientación deseada
        p06 = T_target[:3, 3]
        R06 = T_target[:3, :3]
        
        # Paso 1: Calcular posición del punto de muñeca (origen marco 5)
        z6 = R06[:, 2]  # Vector Z del efector final
        p_wrist = p06 - self.d6 * z6
        
        x_w = p_wrist[0]
        y_w = p_wrist[1]
        z_w = p_wrist[2]
        
        # Paso 2: Calcular q1
        rho = sqrt(x_w**2 + y_w**2)
        
        if config.startswith('right'):
            q1 = atan2(y_w, x_w)
        else:  # left
            q1 = atan2(y_w, x_w) + pi
        
        # Normalizar q1 a [-pi, pi]
        q1 = atan2(sin(q1), cos(q1))
        
        # Paso 3: Calcular q3
        z_prime = z_w - self.L1
        
        # Distancia al punto de muñeca en plano X1-Z1
        D = (rho**2 + z_prime**2 - self.L2**2 - self.d4**2) / (2 * self.L2 * self.d4)
        
        # Verificar alcanzabilidad
        if abs(D) > 1.0:
            raise ValueError(f"Punto fuera del espacio de trabajo. D = {D:.3f}")
        
        if config.endswith('above'):
            q3 = atan2(sqrt(1 - D**2), D)
        else:  # below
            q3 = atan2(-sqrt(1 - D**2), D)
        
        # Paso 4: Calcular q2
        beta = atan2(z_prime, rho)
        phi = atan2(self.d4 * sin(q3), self.L2 + self.d4 * cos(q3))
        
        if config.startswith('right'):
            q2 = beta - phi
        else:  # left
            q2 = beta + phi
        
        # Normalizar q2, q3
        q2 = atan2(sin(q2), cos(q2))
        q3 = atan2(sin(q3), cos(q3))
        
        # Paso 5: Calcular orientación de muñeca (q4, q5, q6)
        # Matriz de transformación hasta la muñeca
        theta1 = q1
        theta2 = q2
        theta3 = q3 + pi/2
        
        T01 = self.dh_matrix(theta1, self.L1, 0, pi/2)
        T12 = self.dh_matrix(theta2, 0, self.L2, 0)
        T23 = self.dh_matrix(theta3, 0, 0, -pi/2)
        T03 = T01 @ T12 @ T23
        
        R03 = T03[:3, :3]
        R36 = R03.T @ R06  # Orientación relativa muñeca-efector
        
        # Extraer ángulos para muñeca esférica
        # R36 = Rz(q4) * Rx(pi/2) * Rz(q5+pi/2) * Rx(pi/2) * Rz(q6)
        
        # Elementos de R36
        r11, r12, r13 = R36[0, 0], R36[0, 1], R36[0, 2]
        r21, r22, r23 = R36[1, 0], R36[1, 1], R36[1, 2]
        r31, r32, r33 = R36[2, 0], R36[2, 1], R36[2, 2]
        
        # Calcular q5
        q5 = atan2(sqrt(r13**2 + r33**2), r23)
        if config.endswith('above'):
            q5 = q5
        else:
            q5 = -q5
        
        # Calcular q4 y q6
        if abs(sin(q5)) > 1e-6:  # Evitar singularidad
            q4 = atan2(r33/sin(q5), -r13/sin(q5))
            q6 = atan2(r22/sin(q5), r21/sin(q5))
        else:
            # Singularidad - configuración de muñeca bloqueada
            q4 = 0  # Valor arbitrario
            q6 = atan2(r11, r12) - q4
        
        # Ajustar según los offsets de la tabla DH
        q5 = q5 - pi/2  # Offset de +pi/2 en theta5
        
        # Normalizar ángulos
        q4 = atan2(sin(q4), cos(q4))
        q5 = atan2(sin(q5), cos(q5))
        q6 = atan2(sin(q6), cos(q6))
        
        return np.array([q1, q2, q3, q4, q5, q6])
    
    def get_all_solutions(self, T_target):
        """Obtener las 4 soluciones posibles"""
        solutions = []
        configs = ['right_above', 'right_below', 'left_above', 'left_below']
        
        for config in configs:
            try:
                q = self.inverse_kinematics(T_target, config)
                solutions.append((q, config))
            except ValueError as e:
                print(f"Configuración {config} no alcanzable: {e}")
                continue
        
        return solutions
    
    def check_solution(self, q, T_target, tolerance=1e-6):
        """Verificar si la solución es correcta"""
        T_calculated = self.forward_kinematics(q)
        
        error_pos = np.linalg.norm(T_target[:3, 3] - T_calculated[:3, 3])
        error_rot = np.linalg.norm(T_target[:3, :3] - T_calculated[:3, :3])
        
        return error_pos < tolerance and error_rot < tolerance

# Ejemplo de uso con casos de prueba
if __name__ == "__main__":
    # Robot con tus parámetros
    robot = Robot6DOF(L1=0.123, L2=0.285, L3=0.100, L4=0.150, L5=0.051, L6=0.040)
    
    print("Robot 6 GDL - Cinemática Inversa")
    print("=" * 50)
    print(f"Parámetros:")
    print(f"L1 = {robot.L1:.3f} m, L2 = {robot.L2:.3f} m")
    print(f"L3 = {robot.L3:.3f} m, L4 = {robot.L4:.3f} m")
    print(f"L5 = {robot.L5:.3f} m, L6 = {robot.L6:.3f} m")
    print(f"d4 = {robot.d4:.3f} m, d6 = {robot.d6:.3f} m")
    print()
    
    # Caso de prueba 1: Posición alcanzable
    print("Caso de prueba 1:")
    T_target1 = np.array([
        [0.5, -0.866, 0, 0.3],
        [0.866, 0.5, 0, 0.1],
        [0, 0, 1, 0.4],
        [0, 0, 0, 1]
    ])
    
    solutions1 = robot.get_all_solutions(T_target1)
    print(f"Soluciones encontradas: {len(solutions1)}")
    
    for i, (q, config) in enumerate(solutions1):
        print(f"\nSolución {i+1} ({config}):")
        print(f"q1: {q[0]:.4f} rad ({np.degrees(q[0]):.2f}°)")
        print(f"q2: {q[1]:.4f} rad ({np.degrees(q[1]):.2f}°)")
        print(f"q3: {q[2]:.4f} rad ({np.degrees(q[2]):.2f}°)")
        print(f"q4: {q[3]:.4f} rad ({np.degrees(q[3]):.2f}°)")
        print(f"q5: {q[4]:.4f} rad ({np.degrees(q[4]):.2f}°)")
        print(f"q6: {q[5]:.4f} rad ({np.degrees(q[5]):.2f}°)")
        
        # Verificar
        is_valid = robot.check_solution(q, T_target1)
        print(f"✓ Solución válida" if is_valid else "✗ Solución inválida")
    
    # Caso de prueba 2: Otra posición
    print("\n" + "="*50)
    print("Caso de prueba 2:")
    T_target2 = np.array([
        [1, 0, 0, 0.2],
        [0, 0, -1, -0.1],
        [0, 1, 0, 0.3],
        [0, 0, 0, 1]
    ])
    
    solutions2 = robot.get_all_solutions(T_target2)
    print(f"Soluciones encontradas: {len(solutions2)}")
    
    for i, (q, config) in enumerate(solutions2):
        print(f"\nSolución {i+1} ({config}):")
        print(f"q1: {q[0]:.4f} rad, q2: {q[1]:.4f} rad, q3: {q[2]:.4f} rad")
        print(f"q4: {q[3]:.4f} rad, q5: {q[4]:.4f} rad, q6: {q[5]:.4f} rad")
        
        is_valid = robot.check_solution(q, T_target2)
        print(f"✓ Solución válida" if is_valid else "✗ Solución inválida")
    
    # Función para probar un punto específico
    def test_point(robot, x, y, z, roll=0, pitch=0, yaw=0):
        """Probar un punto específico en el espacio"""
        print(f"\nProbando punto: x={x:.3f}, y={y:.3f}, z={z:.3f}")
        
        # Crear matriz de transformación homogénea
        cy, sy = cos(yaw), sin(yaw)
        cp, sp = cos(pitch), sin(pitch)
        cr, sr = cos(roll), sin(roll)
        
        R = np.array([
            [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
            [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
            [-sp, cp*sr, cp*cr]
        ])
        
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = [x, y, z]
        
        try:
            solutions = robot.get_all_solutions(T)
            print(f"Soluciones encontradas: {len(solutions)}")
            return solutions
        except Exception as e:
            print(f"Error: {e}")
            return []
    
    # Probar algunos puntos específicos
    print("\n" + "="*50)
    print("Pruebas de puntos específicos:")
    
    # Punto dentro del espacio de trabajo
    test_point(robot, 0.3, 0.1, 0.2)
    
    # Punto cerca del límite
    test_point(robot, 0.1, 0.0, 0.1)