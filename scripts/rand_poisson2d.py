import xml.etree.ElementTree as ET
import trimesh
import numpy as np
import scipy as sp
import scipy.stats
import os
import copy
import argparse

PATH_RESOURCES = os.path.join(os.path.dirname(os.path.realpath(__file__)), '../resources')
PATH_WORLDS = os.path.join(PATH_RESOURCES, 'worlds/')
PATH_MODELS = os.path.join(PATH_RESOURCES, 'environment_assets/')

## generate random pose values
def random_poses(n, radius, range, seed=None):
    poisson_engine = sp.stats.qmc.PoissonDisk(
        d=2,
        radius=radius / range,
        ncandidates=100,
        seed=seed,
    )
    return (poisson_engine.random(n) - np.array([0.5, 0.5])) * range

if __name__ == '__main__':
    ## Set up argument parsing
    parser = argparse.ArgumentParser(description='Generate a random SDF world with vertical pillars using 2D Poisson disk sampling.')
    parser.add_argument(
        '--radius', '-r',
        type=float,
        default=3.0,
        help='Poisson disk radius for obstacle generation (choose density from 1.5 to 3.0). Default is 3.0.'
    )
    parser.add_argument(
        '--pillar_radius', '--sphere_radius', '-pr', '-sr',
        dest='pillar_radius',
        type=float,
        default=0.5,
        help='Radius of the vertical pillar obstacles (default: 0.5).'
    )
    parser.add_argument(
        '--pillar_radius_range', '-prr',
        type=float, nargs=2, default=None, metavar=('LO', 'HI'),
        help='Give every pillar its own radius, uniform in [LO, HI] (overrides --pillar_radius). The radii are '
             'drawn after all centres, from numpy default_rng(base seed + 7), as the double-integrator benchmark '
             '(neural_method_ablation_2d/double_integrator, --pillar-radius-range) does, so a seed gives the '
             'same world in both.'
    )
    parser.add_argument(
        '--seed', '-s',
        type=int,
        default=None,
        help='Base random seed (default: random per run).'
    )
    parser.add_argument(
        '--name', '-n',
        default=None,
        help='Write the world as <name>.sdf with its own mesh random_pillars_<name>.dae, so several '
             'worlds can be generated at once (default: random2d.sdf and random_pillars.dae).'
    )
    parser.add_argument(
        '--world_dir',
        default=PATH_WORLDS,
        help='Directory the SDF file is written to (default: resources/worlds).'
    )
    args = parser.parse_args()

    ## load the SDF file
    tree = ET.parse(os.path.join(PATH_WORLDS, 'empty.sdf'))
    root = tree.getroot()

    ## find the <world> element
    world = root.find('world')
    if world is None:
        raise ValueError('no <world> element found in the SDF file')

    ## uncap simulation speed
    physics = world.find('physics')
    if physics is None:
        # IGNITION GAZEBO FIX: Default physics tags use type 'ignored' as plugins handle the actual math
        physics = ET.SubElement(world, 'physics', name='1ms', type='ignored')
        max_step = ET.SubElement(physics, 'max_step_size')
        max_step.text = '0.001'

    # ---------------------------------------------------------
    # SPEED CAP SETTINGS
    # Change TARGET_RTF to test your hardware limit (e.g., 2.0, 3.0, 5.0)
    # ---------------------------------------------------------
    TARGET_RTF = 1.0
    STEP_SIZE = 0.001 # This must match your <max_step_size>

    # Set real_time_factor (The target speed multiplier)
    rt_factor = physics.find('real_time_factor')
    if rt_factor is None:
        rt_factor = ET.SubElement(physics, 'real_time_factor')
    rt_factor.text = str(TARGET_RTF)

    # Set real_time_update_rate (How many physics steps per real second to achieve the RTF)
    rt_update_rate = physics.find('real_time_update_rate')
    if rt_update_rate is None:
        rt_update_rate = ET.SubElement(physics, 'real_time_update_rate')

    update_rate_val = int(TARGET_RTF / STEP_SIZE)
    rt_update_rate.text = str(update_rate_val)

    ## add random obstacles
    poisson_radius = args.radius
    chunks_radius = [poisson_radius] * 3 # choose density form 1.5 to 3.0 for a good distribution

    # Generate a random base seed for this specific run unless one is given
    base_seed = args.seed if args.seed is not None else np.random.randint(0, 1000000)
    print(f'base seed: {base_seed}')

    poisson_domain_size = 8
    x_offset = 2 + poisson_domain_size / 2
    meshes = []
    # vertical pillar spanning the full corridor height (floor to ceiling)
    base_mesh = trimesh.creation.cylinder(radius=args.pillar_radius, height=poisson_domain_size)

    centers = []
    for j, r in enumerate(chunks_radius):
        poisson_obs = random_poses(1000, r, poisson_domain_size, seed=base_seed+j)
        n_obstacles = poisson_obs.shape[0]
        print(f'placing {n_obstacles} obstacles in the chunk {j} (Poisson radius: {r})')
        centers += [(pos[0] + x_offset, pos[1]) for pos in poisson_obs]
        x_offset += poisson_domain_size + 1

    if args.pillar_radius_range is not None:
        radii = np.random.default_rng(base_seed + 7).uniform(*args.pillar_radius_range, len(centers))
    else:
        radii = np.full(len(centers), args.pillar_radius)
    for (cx, cy), pr in zip(centers, radii):
        mesh = base_mesh.copy() if args.pillar_radius_range is None else \
            trimesh.creation.cylinder(radius=pr, height=poisson_domain_size)
        mesh.apply_translation([cx, cy, poisson_domain_size / 2])
        meshes.append(mesh)

    ## export dae
    # IGNITION GAZEBO FIX: Ensure absolute path resolution
    mesh_name = 'random_pillars.dae' if args.name is None else f'random_pillars_{args.name}.dae'
    mesh_filename = os.path.abspath(os.path.join(PATH_MODELS, mesh_name))
    merged_mesh = trimesh.util.concatenate(meshes)
    merged_mesh.export(mesh_filename)

    ## add model to sdf
    model = ET.SubElement(world, 'model', name='random_pillars')
    static = ET.SubElement(model, 'static')
    static.text = 'true'
    link = ET.SubElement(model, 'link', name='base_link')

    visual = ET.SubElement(link, 'visual', name='merged_visual')
    visual_geom = ET.SubElement(visual, 'geometry')
    visual_mesh = ET.SubElement(visual_geom, 'mesh')
    visual_uri = ET.SubElement(visual_mesh, 'uri')
    # IGNITION GAZEBO FIX: Prepend standard file URI protocol
    visual_uri.text = f'file://{mesh_filename}'

    collision = ET.SubElement(link, 'collision', name='merged_collision')
    collision_geom = ET.SubElement(collision, 'geometry')
    collision_mesh = ET.SubElement(collision_geom, 'mesh')
    collision_uri = ET.SubElement(collision_mesh, 'uri')
    # IGNITION GAZEBO FIX: Prepend standard file URI protocol
    collision_uri.text = f'file://{mesh_filename}'

    ## update ground
    s_x = len(chunks_radius) * (poisson_domain_size + 1) + 4  # from -1m to 1m past the obstacles
    c_x = s_x / 2 - 1
    for model in world.findall('model'):
        if model.get('name') == 'ground_plane':
            field = model.find('link/collision/geometry/box/size')
            field.text = f'{s_x} {poisson_domain_size} 0.1'
            field = model.find('link/visual/geometry/box/size')
            field.text = f'{s_x} {poisson_domain_size} 0.1'
            field = model.find('link/pose')
            field.text = f'{c_x} 0 -0.05 0 0 0'
            ground = model
            break

    ## add ceiling
    ceil = copy.deepcopy(ground)
    ceil.set('name', 'ceil')
    field = ceil.find('link/pose')
    field.text = f'{c_x} 0 {poisson_domain_size + 0.05} 0 0 0'
    world.append(ceil)

    ## add left wall
    lwall = copy.deepcopy(ground)
    lwall.set('name', 'lwall')
    field = lwall.find('link/pose')
    field.text = f'{c_x} {poisson_domain_size / 2} {poisson_domain_size / 2} 1.57 0 0'
    world.append(lwall)

    ## add right wall
    rwall = copy.deepcopy(ground)
    rwall.set('name', 'rwall')
    field = rwall.find('link/pose')
    field.text = f'{c_x} {- poisson_domain_size / 2} {poisson_domain_size / 2} 1.57 0 0'
    world.append(rwall)

    ## write the updated SDF file to a new file
    world_name = 'random2d.sdf' if args.name is None else f'{args.name}.sdf'
    tree.write(os.path.join(args.world_dir, world_name), xml_declaration=True, method='xml', encoding='UTF-8')

    print('randomization complete, new world file saved')
