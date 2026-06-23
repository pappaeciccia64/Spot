#spotSDK/spotUtils.py

from bosdyn.client.robot_state import RobotStateClient
from bosdyn.client.frame_helpers import get_a_tform_b, VISION_FRAME_NAME, BODY_FRAME_NAME, ODOM_FRAME_NAME

def getPosition(robot_state_client):
    """Il RobotStateClient è il client del SDK che ti permette di leggere lo stato del robot:
    posizioni articolazioni
    battery
    trasformazioni tra frame
    velocità
    ecc.
    Qui lo usi per ottenere lo snapshot delle trasformazioni."""
    robot_state = robot_state_client.get_robot_state()
    transforms_snapshot = robot_state.kinematic_state.transforms_snapshot
    """robot_state.kinematic_state.transforms_snapshot è un oggetto che contiene tutte le 
    trasformazioni note tra i frame del robot in un dato istante.
    Spot mantiene una transform tree simile a TF di ROS."""
    vision_tform_body = get_a_tform_b(transforms_snapshot, VISION_FRAME_NAME, BODY_FRAME_NAME)
    """Restituisce la trasformazione A_T_B, cioè:
    la posa del frame B espressa nel frame A.
    La posizione del BODY frame (centro del robot) espressa nel frame VISION.
    Il frame VISION è la base del mondo costruito da Spot tramite SLAM visivo."""
    return vision_tform_body.x, vision_tform_body.y, vision_tform_body.z, vision_tform_body.rotation
"""vision_tform_body è un oggetto SE3 con:
    x, y, z → posizione del robot nel mondo VISION
    rotation → quaternion della rotazione BODY→VISION
    Quindi la funzione getPosition() restituisce:
    posizione del robot nella mappa VISION
    orientamento del robot nella mappa VISION"""