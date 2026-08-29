import numpy as np
from math import pi, sin, cos

class Robot6DOF:
    def __init__(self, L1: float = 0.123, L2: float = 0.285, L3: float = 0.100, 
                 L4: float = 0.150, L5: float = 0.091, L6: float = 0.00):
        self.L1 = L1
        self.L2 = L2
        self.L3 = L3
        self.L4 = L4
        self.L5 = L5
        self.L6 = L6
        
        # Parámetros DH según la tabla proporcionada
        self.dh_params = [
            {'theta': 'q1',     'd': L1,    'a': 0,      'alpha': pi/2},
            {'theta': 'q2',     'd': 0,     'a': L2,     'alpha': 0},
            {'theta': 'q3+π/2', 'd': 0,     'a': 0,      'alpha': -pi/2},
            {'theta': 'q4',     'd': L3+L4, 'a': 0,      'alpha': pi/2},
            {'theta': 'q5+π/2', 'd': 0,     'a': 0,      'alpha': pi/2},
            {'theta': 'q6',     'd': L5+L6, 'a': 0,      'alpha': 0}
        ]
    
    def dh_matrix(self, theta, d, a, alpha):
        """
        Matriz de transformación Denavit-Hartenberg
        """
        ct = cos(theta)
        st = sin(theta)
        ca = cos(alpha)
        sa = sin(alpha)
        
        return np.array([
            [ct,    -st*ca,     st*sa,      a*ct],
            [st,    ct*ca,      -ct*sa,     a*st],
            [0,     sa,         ca,         d],
            [0,     0,          0,          1]
        ])
    
    def forward_kinematics(self, q):
        """
        Cinemática directa completa del robot
        q: array de 6 elementos [q1, q2, q3, q4, q5, q6] en radianes
        Retorna: Matriz 4x4 de transformación homogénea T06
        """
        # Aplicar offsets según la tabla DH - CORREGIDO
        # Los offsets se aplican directamente a las variables articulares
        theta1 = q[0]                    # q1
        theta2 = q[1]                    # q2  
        theta3 = q[2]                    # q3 (sin offset +π/2 aquí)
        theta4 = q[3]                    # q4
        theta5 = q[4]                    # q5 (sin offset +π/2 aquí)
        theta6 = q[5]                    # q6
        
        # Matrices de transformación individuales CON OFFSETS INCORPORADOS
        T01 = self.dh_matrix(theta1, self.L1, 0, pi/2)
        T12 = self.dh_matrix(theta2, 0, self.L2, 0)
        T23 = self.dh_matrix(theta3 + pi/2, 0, 0, -pi/2)  # Offset aplicado aquí
        T34 = self.dh_matrix(theta4, self.L3 + self.L4, 0, pi/2)
        T45 = self.dh_matrix(theta5 + pi/2, 0, 0, pi/2)   # Offset aplicado aquí
        T56 = self.dh_matrix(theta6, self.L5 + self.L6, 0, 0)
        
        # Transformación completa
        T02 = T01 @ T12
        T03 = T02 @ T23
        T04 = T03 @ T34
        T05 = T04 @ T45
        T06 = T05 @ T56
        
        return T06, [T01, T12, T23, T34, T45, T56]
    
    def forward_kinematics_debug(self, q):
        """
        Versión de depuración que muestra cálculos intermedios
        """
        print(f"\n=== CINEMÁTICA DIRECTA DEBUG ===")
        print(f"Ángulos de entrada: {np.degrees(q)}°")
        
        # Aplicar offsets
        theta1 = q[0]
        theta2 = q[1]  
        theta3 = q[2]
        theta4 = q[3]
        theta5 = q[4]
        theta6 = q[5]
        
        print(f"Theta con offsets: θ1={theta1:.3f}, θ2={theta2:.3f}, θ3={theta3+pi/2:.3f}, θ4={theta4:.3f}, θ5={theta5+pi/2:.3f}, θ6={theta6:.3f}")
        
        # Calcular matrices individuales
        T01 = self.dh_matrix(theta1, self.L1, 0, pi/2)
        T12 = self.dh_matrix(theta2, 0, self.L2, 0)
        T23 = self.dh_matrix(theta3 + pi/2, 0, 0, -pi/2)
        T34 = self.dh_matrix(theta4, self.L3 + self.L4, 0, pi/2)
        T45 = self.dh_matrix(theta5 + pi/2, 0, 0, pi/2)
        T56 = self.dh_matrix(theta6, self.L5 + self.L6, 0, 0)
        
        print(f"\nT01 posición: {T01[:3, 3]}")
        print(f"T12 posición: {T12[:3, 3]}")
        print(f"T23 posición: {T23[:3, 3]}")
        print(f"T34 posición: {T34[:3, 3]}")
        print(f"T45 posición: {T45[:3, 3]}")
        print(f"T56 posición: {T56[:3, 3]}")
        
        # Calcular transformaciones acumuladas
        T02 = T01 @ T12
        T03 = T02 @ T23
        T04 = T03 @ T34
        T05 = T04 @ T45
        T06 = T05 @ T56
        
        print(f"\nPosiciones acumuladas:")
        print(f"T02: {T02[:3, 3]}")
        print(f"T03: {T03[:3, 3]}")
        print(f"T04: {T04[:3, 3]}")
        print(f"T05: {T05[:3, 3]}")
        print(f"T06: {T06[:3, 3]}")
        
        return T06, [T01, T12, T23, T34, T45, T56]
    
    def get_joint_positions(self, q):
        """
        Obtener las posiciones de todas las articulaciones
        """
        T06, matrices = self.forward_kinematics(q)
        
        # Posición del origen de cada marco
        positions = []
        current_T = np.eye(4)
        
        for i, T in enumerate(matrices):
            current_T = current_T @ T
            positions.append(current_T[:3, 3])
        
        return np.array(positions)
    
    def extract_pose(self, T):
        """
        Extraer posición y ángulos de Euler (RPY) de la matriz de transformación
        """
        # Posición
        position = T[:3, 3]
        
        # Orientación - Matriz de rotación
        R = T[:3, :3]
        
        # Convertir a ángulos de Euler ZYX (Roll, Pitch, Yaw)
        sy = np.sqrt(R[0,0]**2 + R[1,0]**2)
        
        singular = sy < 1e-6
        
        if not singular:
            roll = np.arctan2(R[2,1], R[2,2])
            pitch = np.arctan2(-R[2,0], sy)
            yaw = np.arctan2(R[1,0], R[0,0])
        else:
            roll = np.arctan2(-R[1,2], R[1,1])
            pitch = np.arctan2(-R[2,0], sy)
            yaw = 0
        
        return position, np.array([roll, pitch, yaw])
    
    def print_dh_table(self):
        """
        Imprimir la tabla DH del robot
        """
        print("Tabla de parámetros Denavit-Hartenberg:")
        print("┌─────┬──────────┬──────┬──────┬──────────┐")
        print("│ Esl │   θ      │  d   │  a   │   α      │")
        print("├─────┼──────────┼──────┼──────┼──────────┤")
        
        for i, params in enumerate(self.dh_params):
            print(f"│  {i}  │ {params['theta']:8} │ {params['d']:.3f} │ {params['a']:.3f} │ {params['alpha']:8.3f} │")
        
        print("└─────┴──────────┴──────┴──────┴──────────┘")

# Ejemplo de uso CORREGIDO
if __name__ == "__main__":
    # Crear robot con tus parámetros
    robot = Robot6DOF(L1=0.123, L2=0.285, L3=0.100, L4=0.150, L5=0.051, L6=0.040)
    
    print("CINEMÁTICA DIRECTA - ROBOT 6 GDL (CORREGIDO)")
    print("=" * 60)
    
    # Mostrar parámetros
    robot.print_dh_table()
    print()
    
    # Caso de prueba 1: Posición home CON DEPURACIÓN
    print("Caso 1: Posición Home (todas las articulaciones en 0)")
    q_home = np.array([0, 0, 0, 0, 0, 0])
    
    # Usar versión de depuración
    T06, _ = robot.forward_kinematics_debug(q_home)
    pos, orient = robot.extract_pose(T06)
    
    print(f"\nResultado final:")
    print(f"Ángulos articulares: {np.degrees(q_home)}°")
    print(f"Posición del efector: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}] m")
    print(f"Orientación (RPY): [{np.degrees(orient[0]):.1f}, {np.degrees(orient[1]):.1f}, {np.degrees(orient[2]):.1f}]°")
    print()
    
    # Verificar manualmente la posición esperada
    print("Verificación manual:")
    # En home: q1=0, q2=0, q3=0 (pero con offset +π/2), etc.
    # Posición debería ser aproximadamente: x ≈ L2 + (L3+L4) = 0.285 + 0.250 = 0.535
    # Pero hay que considerar el offset de π/2 en q3 que afecta la orientación
    expected_x = robot.L2 + (robot.L3 + robot.L4)
    print(f"Posición X esperada ≈ L2 + (L3+L4) = {expected_x:.3f} m")
    print(f"Posición Z esperada ≈ L1 = {robot.L1:.3f} m")
    print()
    
    # Caso de prueba 2: Otras configuraciones
    print("Caso 2: Otras configuraciones de prueba")
    test_configs = [
        ([0, 0, 0, 0, 0, 0], "Home"),
        ([0, 90, 0, 0, 0, 0], "Hombro 90°"),
        ([0, 0, 90, 0, 0, 0], "Codo 90°"),
    ]
    
    for q_deg, desc in test_configs:
        q_rad = np.radians(q_deg)
        T06, _ = robot.forward_kinematics(q_rad)
        pos, orient = robot.extract_pose(T06)
        
        print(f"\n{desc}:")
        print(f"  Articulaciones: {q_deg}°")
        print(f"  Posición: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}] m")
        print(f"  Orientación: [{np.degrees(orient[0]):.1f}, {np.degrees(orient[1]):.1f}, {np.degrees(orient[2]):.1f}]°")