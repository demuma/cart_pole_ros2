#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty

import time
import random
import math
from deap import base, creator, tools

# DEAP Klassen initialisieren (wichtig: nur einmal außerhalb der Node-Klasse)
creator.create("FitnessMulti", base.Fitness, weights=(-1.0, 1.0))  # X-Displacement minimieren, Höhe maximieren
creator.create("Individual", list, fitness=creator.FitnessMulti)

class PidOptimizerNode(Node):
    def __init__(self):
        super().__init__('pid_gain_optimizer')
        
        # Aktuelle Sensorwerte
        self.cart_pose_x = 0.0
        self.pole_angle_y = 0.0

        # ROS 2 Publisher (erwartet MultiArray für den JointGroupPositionController)
        self.pub_cart = self.create_publisher(Float64MultiArray, '/cart_controller/commands', 10)

        # ROS 2 Subscriber für Gelenkdaten
        self.sub_joint_states = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_states_callback,
            10
        )

        # Service Client zum Zurücksetzen der Simulation in Gazebo
        self.reset_client = self.create_client(Empty, '/gazebo/reset_simulation')
        while not self.reset_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Warte auf Service /gazebo/reset_simulation...')

    def joint_states_callback(self, msg):
        """Aktualisiert permanent die Gelenkzustände."""
        try:
            cart_idx = msg.name.index('cart_joint')
            pole_idx = msg.name.index('pole_joint')
            
            self.cart_pose_x = msg.position[cart_idx]
            self.pole_angle_y = msg.position[pole_idx]
        except ValueError:
            pass

    def reset_gazebo_simulation(self):
        """Ruft den Reset-Service asynchron auf und wartet auf Bestätigung."""
        req = Empty.Request()
        future = self.reset_client.call_async(req)
        # Blockiert nur kurz, bis die Simulation zurückgesetzt wurde
        rclpy.spin_until_future_complete(self, future)

    def gain_evaluation(self, individual):
        """Simuliert das Individuum für 1000 Schritte (5 Sekunden) und berechnet die Fitness."""
        self.get_logger().info(f"Testen von Individuum: {individual}")

        # Reglergewinne extrahieren
        Kp_y, Ki_y, Kd_y, Kp_p, Ki_p, Kd_p = individual
        time_interval = 0.005 # 200 Hz

        # Simulation zurücksetzen
        self.reset_gazebo_simulation()
        time.sleep(0.1) # Kurze Pause, damit sich die Physik fängt

        # Reglerspeicher zurücksetzen
        target_yaw_angle = 0.0
        target_cart_pose_x = 0.0
        last_error_yaw = 0.0
        last_error_pos = 0.0
        integral_position_error = 0.0
        integral_yaw_error = 0.0
        
        # Fitness-Metriken
        pole_tip_height_sum = 0.0
        x_displacement_sum = 0.0

        for _ in range(1000):
            start_time = time.time()

            # WICHTIG: Erlaubt ROS 2, den Subscriber-Callback auszuführen 
            # und die Werte self.cart_pose_x und self.pole_angle_y zu aktualisieren!
            rclpy.spin_once(self, timeout_sec=0.001)

            # Berechnung der Pendelspitzen-Höhe (Trigonometrisch basierend auf Gelenkwinkel)
            # Da die Stange 1m lang ist und nach unten zeigt bei Winkel 0: z = -cos(winkel)
            pole_tip_pose_z = -math.cos(self.pole_angle_y)
            pole_tip_height_sum += pole_tip_pose_z

            # 1. Pendel-Regler (Winkel)
            error_yaw = target_yaw_angle - self.pole_angle_y
            integral_yaw_error += (error_yaw + last_error_yaw) * time_interval / 2.0
            effort_yaw = -(Kp_y * error_yaw + 
                           Ki_y * integral_yaw_error +
                           Kd_y * (error_yaw - last_error_yaw) / time_interval)

            # 2. Wagen-Regler (Position)
            error_pos = target_cart_pose_x - self.cart_pose_x
            integral_position_error += (error_pos + last_error_pos) * time_interval / 2.0
            x_displacement_sum += abs(self.cart_pose_x)
            
            effort_pos = -(Kp_p * error_pos + 
                           Ki_p * integral_position_error +
                           Kd_p * (error_pos - last_error_pos) / time_interval)   

            # Gesamtkraft senden
            effort = effort_yaw + effort_pos    
            
            last_error_yaw = error_yaw
            last_error_pos = error_pos

            # Befehl publishen
            command_msg = Float64MultiArray()
            command_msg.data = [effort]
            self.pub_cart.publish(command_msg)

            # Präzises Timing einhalten
            elapsed = time.time() - start_time
            if elapsed < time_interval:
                time.sleep(time_interval - elapsed)
        
        self.get_logger().info(f"-> Ergebnis: x_disp={x_displacement_sum:.2f}, height_sum={pole_tip_height_sum:.2f}\n")  
        return x_displacement_sum, pole_tip_height_sum


def run_genetic_algorithm(node):
    """Führt den genetischen Algorithmus mithilfe der Node aus."""
    node.get_logger().info("##### Starte Genetische Optimierung #####")
    
    toolbox = base.Toolbox()
    toolbox.register("attr_gene", random.uniform, 0.0, 20.0)
    toolbox.register("evaluate", node.gain_evaluation)
    toolbox.register("mate", tools.cxBlend, alpha=0.2)
    toolbox.register("select", tools.selTournament, tournsize=3)

    N_GEN = 6        # Anzahl Generationen
    POP_SIZE = 60    # Populationsgröße
    CX_PB = 0.5      # Crossover-Wahrscheinlichkeit
    MUT_PB = 0.3     # Mutations-Wahrscheinlichkeit

    random.seed(time.time())

    points_number = 6 # 6 PID Parameter zum Optimieren
    toolbox.register("mutate", tools.mutGaussian, mu=0.0, sigma=0.5, indpb=0.2)
    toolbox.register("individual", tools.initRepeat, creator.Individual, toolbox.attr_gene, points_number)
    toolbox.register("population", tools.initRepeat, list, toolbox.individual)

    pop = toolbox.population(n=POP_SIZE)

    # Erste Evaluation der Population
    fitnesses = list(map(toolbox.evaluate, pop))
    for ind, fit in zip(pop, fitnesses):
        ind.fitness.values = fit
    
    node.get_logger().info(f"  {len(pop)} Individuen evaluiert.")

    g = 0
    while g < N_GEN:
        g += 1
        node.get_logger().info(f"-- Generation {g} --")

        offspring = toolbox.select(pop, len(pop))
        offspring = list(map(toolbox.clone, offspring))

        for child1, child2 in zip(offspring[::2], offspring[1::2]):
            if random.random() < CX_PB:
                toolbox.mate(child1, child2)
                del child1.fitness.values
                del child2.fitness.values

        for mutant in offspring:
            if random.random() < MUT_PB:
                toolbox.mutate(mutant)
                del mutant.fitness.values

        invalid_ind = [ind for ind in offspring if not ind.fitness.valid]

        fitnesses = map(toolbox.evaluate, invalid_ind)
        for ind, fit in zip(invalid_ind, fitnesses):
            ind.fitness.values = fit

        pop[:] = offspring
        
        fits0 = [ind.fitness.values[0] for ind in pop]

        mean = sum(fits0) / len(pop)
        sum2 = sum(x * x for x in fits0)
        std = abs(sum2 / len(pop) - mean**2)**0.5

        node.get_logger().info(f"  Min {min(fits0):.4f}")
        node.get_logger().info(f"  Max {max(fits0):.4f}")
        node.get_logger().info(f"  Avg {mean:.4f}")
        node.get_logger().info(f"  Std {std:.4f}")

    best_ind = tools.selBest(pop, 1)[0]
    node.get_logger().info(f"Beste Parameter: {best_ind}, Fitness: {best_ind.fitness.values}")


def main(args=None):
    rclpy.init(args=args)
    node = PidOptimizerNode()
    
    try:
        # Da der GA-Loop die Kontrolle übernimmt, übergeben wir die Node an den GA
        run_genetic_algorithm(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
