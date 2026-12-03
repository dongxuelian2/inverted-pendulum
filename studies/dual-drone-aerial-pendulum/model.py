"""Six-degree rigid bodies, physical rotor mixing, and momentum-preserving grasps."""

from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation

G = np.array([0.,0.,-9.81])
UP = np.array([0.,0.,1.])
M_DRONE = .55
M_ROD = .019
J_DRONE = np.diag([.0030,.0030,.0055])
J_ROD = np.diag([7.8e-5,7.8e-5,8e-6])
HALF_ROD = .11
MAST = .215
ARM = .115
ROTOR_RADIUS = .062
ROTOR_LIMIT = 6.
YAW_COEFFICIENT = .016
ROTOR_ARMS = ARM*np.asarray([[1.,1.,0.],[-1.,1.,0.],[-1.,-1.,0.],[1.,-1.,0.]])
MIX = np.vstack([np.ones(4), ROTOR_ARMS[:,1], -ROTOR_ARMS[:,0],
                 YAW_COEFFICIENT*np.array([1.,-1.,1.,-1.])])
INVERSE_MIX = np.linalg.inv(MIX)


def matrix(q):
    w,x,y,z = q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def quat(r):
    return np.roll(Rotation.from_matrix(r).as_quat(),1)


def rate(q,w):
    return .5*np.r_[-q[1:]@w,q[0]*w+np.cross(q[1:],w)]


def shift_inertia(x):
    return (x@x)*np.eye(3)-np.outer(x,x)


@dataclass(frozen=True)
class Body:
    mass: float
    inertia: np.ndarray
    center: np.ndarray
    rod_arm: np.ndarray | None = None
    rod_rotation: np.ndarray | None = None
    inverse: np.ndarray | None = None

    def __post_init__(self):
        object.__setattr__(self,"inverse",np.linalg.inv(self.inertia))


DRONE=Body(M_DRONE,J_DRONE,np.zeros(3))
ROD=Body(M_ROD,J_ROD,np.zeros(3))


def gripped(arm, orient):
    center = M_ROD*arm/(M_DRONE+M_ROD)
    inertia = (J_DRONE+M_DRONE*shift_inertia(center)+orient@J_ROD@orient.T
               + M_ROD*shift_inertia(arm-center))
    return Body(M_DRONE+M_ROD,inertia,center,arm,orient)


LOADED=gripped((MAST+HALF_ROD)*UP,np.eye(3))


def state(p, r=np.eye(3), v=np.zeros(3), w=np.zeros(3)):
    return np.r_[p,v,quat(r),w]


def datum(z, body):
    r = matrix(z[6:10])
    arm = r@body.center
    return z[:3]-arm,z[3:6]-np.cross(r@z[10:],arm),r


def palm(z, body):
    p,v,r=datum(z,body)
    arm=MAST*r[:,2]
    return p+arm,v+np.cross(r@z[10:],arm)


def rod_state(z, body):
    p,v,r=datum(z,body)
    arm=r@body.rod_arm
    orient=r@body.rod_rotation
    return state(p+arm,orient,v+np.cross(r@z[10:],arm),orient.T@r@z[10:])


def separate(z, body):
    p,v,r=datum(z,body)
    return state(p,r,v,z[10:]),rod_state(z,body)


def thrust_power(rotors):
    # Ideal disk-induced power, scaled by an electrical efficiency.
    return np.sum(rotors**1.5,axis=-1)/(np.sqrt(2*1.20*np.pi*ROTOR_RADIUS**2)*.72)


def rhs(z, body, rotors=None, wind=None):
    r = matrix(z[6:10])
    w = z[10:]
    actual = np.zeros(4) if rotors is None else MIX@rotors
    force = actual[0]*r[:,2]
    torque = actual[1:]-np.cross(body.center,actual[0]*UP)
    if wind is not None:
        force = force + wind
    alpha = body.inverse@(torque-np.cross(w,body.inertia@w))
    return np.r_[z[3:6], G+force/body.mass, rate(z[6:10],w),alpha]


def kinetic(z,body):
    return .5*body.mass*(z[3:6]@z[3:6])+.5*z[10:]@body.inertia@z[10:]


def grasp(drone, rod):
    p,v,r=datum(drone,DRONE)
    rr=matrix(rod[6:10])
    body=gripped(r.T@(rod[:3]-p),r.T@rr)
    center = p+r@body.center
    linear = M_DRONE*v+M_ROD*rod[3:6]
    moment = (r@J_DRONE@drone[10:]+rr@J_ROD@rod[10:]
              +np.cross(p-center,M_DRONE*v)+np.cross(rod[:3]-center,M_ROD*rod[3:6]))
    post = state(center,r,linear/body.mass,body.inverse@(r.T@moment))
    return post,body,{"loss_J":float(kinetic(drone,DRONE)+kinetic(rod,ROD)-kinetic(post,body)),
                       "linear_defect_Ns":float(np.linalg.norm(body.mass*post[3:6]-linear)),
                       "angular_defect_Nms":float(np.linalg.norm(r@body.inertia@post[10:]-moment))}


def tip(rod, side):
    r = matrix(rod[6:10])
    arm = side*HALF_ROD*r[:,2]
    return rod[:3]+arm,rod[3:6]+np.cross(r@rod[10:],arm)


def airframe_clearance(z, body, rod):
    p,_,r=datum(z,body)
    motors=p+ROTOR_ARMS@r.T
    a,b=tip(rod,-1)[0],tip(rod,1)[0]
    delta=b-a
    t=np.clip((motors-a)@delta/(delta@delta),0,1)
    return float(np.min(np.linalg.norm(motors-a-t[:,None]*delta,axis=1))
                 -ROTOR_RADIUS-.012)
