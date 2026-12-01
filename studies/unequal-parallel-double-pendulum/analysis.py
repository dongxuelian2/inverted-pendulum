"""Linear degeneracy, scaling and frequency-selective energy transfer."""

from dataclasses import replace

import numpy as np
from scipy.integrate import solve_ivp

from model import Plant


def spectrum(plant,signs=(1,1)):
    a,b=plant.force_pair(signs)
    time=np.sqrt(plant.lengths[0]/plant.gravity)
    scale=np.diag([1/plant.lengths[0],1,1,time/plant.lengths[0],time,time])
    a=time*scale@a@np.linalg.inv(scale)
    b=time*scale@b
    # Input is scaled by nominal supported weight before building the matrix.
    b=b*plant.translated_mass*plant.gravity
    columns=[b]
    for _ in range(5):
        columns.append(a@columns[-1])
    singular=np.linalg.svd(np.column_stack(columns),compute_uv=False)
    return singular


def pole_grid(length_count=52,inertia_count=44):
    plant=Plant()
    lengths=np.linspace(.70,2.05,length_count)
    ratios=np.linspace(.75,1.47,inertia_count)
    condition=np.empty((inertia_count,length_count))
    for i,k in enumerate(ratios):
        for j,r in enumerate(lengths):
            candidate=replace(plant,lengths=(plant.lengths[0],plant.lengths[0]*r),
                              inertia_factors=(1/3,k/3))
            singular=spectrum(candidate)
            condition[i,j]=np.log10(singular[0]/max(singular[-1],1e-15))
    return {"length_ratio":lengths.tolist(),"inertia_ratio":ratios.tolist(),"log_condition":condition.tolist()}


def resonant_run(plant,target,cycles=9):
    """Drive cart acceleration at one fixed-cart hanging frequency."""
    frequencies=np.sqrt(plant.gravity*plant.first_moments/plant.inertias)
    frequency=frequencies[target]
    horizon=cycles*2*np.pi/frequency
    amplitude=.37

    def force_required(t,z):
        xdd=amplitude*np.cos(frequency*t)
        q,v=z[:3],z[3:]
        moment=plant.first_moments
        ad=(plant.gravity*moment*np.sin(q[1:])-plant.damping_rate*plant.inertias*v[1:]
            -moment*np.cos(q[1:])*xdd)/plant.inertias
        return (plant.translated_mass*xdd+(moment*np.cos(q[1:]))@ad
                -moment@(np.sin(q[1:])*v[1:]**2)+plant.cart_drag*v[0])

    def flow(t,z):
        return plant.dynamics(z,force_required(t,z))
    times=np.linspace(0.,horizon,850)
    result=solve_ivp(flow,(0.,horizon),plant.equilibrium((-1,-1)),t_eval=times,
                     method="DOP853",max_step=.033,atol=1e-11,rtol=1e-9)
    y=result.y.T
    energy=np.array([plant.relative_energies(z) for z in y])
    excitation=energy-energy[0]
    final=excitation[times>times[-1]-2*np.pi/frequency]
    forces=np.array([force_required(t,z) for t,z in zip(times,y)])
    return {"frequencies_hz":(frequencies/(2*np.pi)).tolist(),
            "target":target,"final_cycle_mean_excitation_j":final.mean(axis=0).tolist(),
            "peak_force_n":float(max(abs(forces))),"force":forces,
            "time":times,"state":y,"energy":energy,"flux":np.array([
                plant.modal_energy_flux(z,u) for z,u in zip(y,forces)])}
