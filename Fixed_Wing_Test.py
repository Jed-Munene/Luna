#Fixed_wing_Test

#Created 19/10/2025 , Jed 
# ----------------------------------------------------------------------------------------------------------------------
#   Imports
# ----------------------------------------------------------------------------------------------------------------------


import SUAVE
import numpy as np

from SUAVE.Core                                                                                     import Units
from SUAVE.Attributes.Gases                                                                   import Air
from SUAVE.Plots.Performance.Mission_Plots                                         import *
from SUAVE.Input_Output.OpenVSP                                                       import write
from SUAVE.Methods.Geometry.Two_Dimensional.Planform                 import segment_properties, wing_segmented_planform, wing_planform
from SUAVE.Methods.Propulsion.electric_motor_sizing                          import size_optimal_motor
from SUAVE.Methods.Propulsion                                                            import propeller_design
from SUAVE.Methods.Power.Battery.Sizing                                             import initialize_from_mass

from copy import deepcopy

# ----------------------------------------------------------------------------------------------------------------------
#   Main
# ----------------------------------------------------------------------------------------------------------------------

def main() :
    #setup a vehicle 
    vehicle = setup_vehicle()

    
# ----------------------------------------------------------------------------------------------------------------------
#   Vehicle
# ----------------------------------------------------------------------------------------------------------------------

def setup_vehicle():

    # ------------------------------------------------------------------
    #   Initialize the Vehicle
    # ------------------------------------------------------------------ 
    
    # # Create a vehicle and set level properties 
    vehicle                         = SUAVE.Vehicle()
    vehicle.tag                   = 'Ebee' 

    # ------------------------------------------------------------------
    #   Vehicle-level Properties
    # ------------------------------------------------------------------
    # mass properties
    vehicle.mass_properties.takeoff           = 1.1 * Units.kg   # nominal
    vehicle.mass_properties.max_takeoff       = 1.7 * Units.kg   # maximum
    vehicle.mass_properties.operating_empty   = 0.7 * Units.kg   # frame + payload w/o battery
    vehicle.mass_properties.max_payload       = 0.2 * Units.kg   # camera + sensors
    vehicle.mass_properties.center_of_gravity = [[0.25, 0., 0.]]

    # Envelope (small UAV typical)
    vehicle.envelope.ultimate_load = 5.7
    vehicle.envelope.limit_load    = 3.0

    # --------------------------
    # Main wing
    # --------------------------
    wing                          = SUAVE.Components.Wings.Main_Wing()
    wing.tag                    = 'main_wing'
    wing.origin                = [[0.2, 0., 0.]]
    wing.spans.projected = 1.16 * Units.meter
    wing.chords.root        = 0.25 * Units.meter
    wing.aspect_ratio       = 6.5
    wing.thickness_to_chord = 0.12
    wing.dihedral             = 0.0
    wing.exposed_root_chord_offset = 0.5
    
    # Segment 
    segment             = SUAVE.Components.Wings.Segment()
    segment.tag     = 'Root'
    segment.percent_span_location = 0.0
    segment.twist   = 0.0
    segment.root_chord_percent = 1.0
    segment.dihedral_outboard = 1.0 * Units.degrees
    segment.sweeps.quarter_chord = 8.5 * Units.degrees
    segment.thickness_to_chord = 0.18
    wing.Segments.append(segment)

    # Segment 2 - Mid
    segment  = SUAVE.Components.Wings.Segment()
    segment.tag = 'Section_2'
    segment.percent_span_location = 0.5
    segment.twist = 0.0
    segment.root_chord_percent = 1.0
    segment.dihedral_outboard = 1.0 * Units.degrees
    segment.sweeps.quarter_chord = 0.0 * Units.degrees
    segment.thickness_to_chord = 0.12
    wing.Segments.append(segment)

    # Segment 3 - Tip
    segment = SUAVE.Components.Wings.Segment()
    segment.tag = 'Tip'
    segment.percent_span_location = 1.0
    segment.twist = 0.0
    segment.root_chord_percent = 1.0
    segment.dihedral_outboard = 0.0 * Units.degrees
    segment.sweeps.quarter_chord = 0.0 * Units.degrees
    segment.thickness_to_chord = 0.12
    wing.Segments.append(segment)

    # Automatically fill out geometric properties
    wing = segment_properties(wing)
    wing = wing_segmented_planform(wing)

    ## ALSO SET THE VEHICLE REFERENCE AREA
    vehicle.reference_area         = wing.areas.reference

    # add to vehicle
    vehicle.append_component(wing)

    # Horizontal tail
    htail = SUAVE.Components.Wings.Horizontal_Tail()
    htail.tag = 'horizontal_tail'
    htail.areas.reference = 0.15
    htail.taper = 0.5
    htail.sweeps.quarter_chord = 20. * Units.degrees
    htail.aspect_ratio = 4.0
    htail.thickness_to_chord = 0.12
    htail.dihedral = 0.0
    htail.origin = [[0.60, 0.0, 0.05]]
    vehicle.append_component(htail)

    # Fill out more segment properties automatically
    wing = wing_planform(wing)
    
    # add to vehicle
    vehicle.append_component(wing)  

    # Vertical tail
    vtail = SUAVE.Components.Wings.Vertical_Tail()
    vtail.tag = 'vertical_tail'
    vtail.areas.reference = 0.05
    vtail.taper = 0.5
    vtail.sweeps.quarter_chord = 30 * Units.degrees
    vtail.aspect_ratio = 1.8
    vtail.thickness_to_chord = 0.12
    vtail.origin = [[0.60, 0.0, 0.05]]
    vehicle.append_component(vtail)

    # Fill out more segment properties automatically
    wing = wing_planform(wing)
    
    # add to vehicle
    vehicle.append_component(wing)  

    # Fuselage
    fuse = SUAVE.Components.Fuselages.Fuselage()
    fuse.tag = 'fuselage'
    fuse.lengths.total = 0.80
    fuse.width = 0.15
    fuse.heights.maximum = 0.10

    # Simple lofted body segments (nose, cabin, tail)
    for i, (x_loc, w, h) in enumerate([[0.0,0.05,0.05],[0.3,0.15,0.10],[0.8,0.05,0.05]]):
        segment = SUAVE.Components.Lofted_Body_Segment.Segment()
        segment.tag = f'segment_{i}'
        segment.percent_x_location = x_loc
        segment.width = w
        segment.height = h
        fuse.Segments.append(segment)

     # add to vehicle
    vehicle.append_component(fuse) 

    # ------------------------------------------------------------------
    # Network
    # ------------------------------------------------------------------
    net                              = SUAVE.Components.Energy.Networks.Lift_Cruise()
    net.number_of_lift_rotor_engines = 0       # fixed-wing
    net.number_of_propeller_engines  = 1
    net.identical_propellers         = True
    net.identical_lift_rotors        = True    
    net.voltage                      = 15.2  # V, nominal eBee X battery

    # ------------------------------------------------------------------
    # Electronic Speed Controller
    # ------------------------------------------------------------------
    propeller_esc            = SUAVE.Components.Energy.Distributors.Electronic_Speed_Controller()
    propeller_esc.efficiency = 0.95
    net.propeller_esc        = propeller_esc

    # ------------------------------------------------------------------
    # Payload
    # ------------------------------------------------------------------
    payload                = SUAVE.Components.Energy.Peripherals.Avionics()
    payload.power_draw     = 0.
    net.payload            = payload

    # ------------------------------------------------------------------
    # Avionics
    # ------------------------------------------------------------------
    avionics                = SUAVE.Components.Energy.Peripherals.Avionics()
    avionics.power_draw     = 10. * Units.watts   # small drone electronics
    net.avionics            = avionics    

    # ------------------------------------------------------------------
    # Design Battery
    # ------------------------------------------------------------------
    bat                      = SUAVE.Components.Energy.Storages.Batteries.Constant_Mass.Lithium_Ion_LiNiMnCoO2_18650()
    bat.mass_properties.mass = 0.3   # kg, eBee X standard battery
    bat.max_voltage          = net.voltage   
    initialize_from_mass(bat)    
    net.battery              = bat      

    # ------------------------------------------------------------------
    # Design Propeller
    # ------------------------------------------------------------------
    propeller                        = SUAVE.Components.Energy.Converters.Propeller()
    propeller.origin                 = [[0,0,0]]       # nose location
    propeller.number_of_blades       = 2
    propeller.tip_radius             = 0.13          # m, small prop
    propeller.hub_radius             = 0.01
    propeller.angular_velocity       = 6000        # rpm
    propeller.freestream_velocity    = 30.0            # m/s cruise
    propeller.design_Cl              = 0.6
    propeller.design_thrust          = 1.5           # N approx
    propeller.design_altitude        = 0.0
    propeller.airfoil_geometry       = ['./Airfoils/NACA_4412.txt']
    propeller.airfoil_polars         = [['./Airfoils/Polars/NACA_4412_polar_Re_50000.txt']]
    propeller.airfoil_polar_stations = np.zeros((20),dtype=np.int8).tolist()
    propeller                        = propeller_design(propeller)
    net.propellers.append(propeller)

    # ------------------------------------------------------------------
    # Design Motor
    # ------------------------------------------------------------------
    propeller_motor                      = SUAVE.Components.Energy.Converters.Motor()
    propeller_motor.efficiency           = 0.85
    propeller_motor.nominal_voltage      = bat.max_voltage
    propeller_motor.mass_properties.mass = 0.2          # kg, small motor
    propeller_motor.origin               = propeller.origin
    propeller_motor.propeller_radius     = propeller.tip_radius
    propeller_motor.no_load_current      = 0.1
    # size motor for propeller
    propeller_motor = size_optimal_motor(propeller_motor,propeller)
    net.propeller_motors.append(propeller_motor)    

    # ------------------------------------------------------------------
    # Add network to vehicle
    # ------------------------------------------------------------------
    vehicle.append_component(net)

    # Now account for small excrescence
    vehicle.excrescence_area = 0.01  # small UAV


    return vehicle

    # =============================================================================
    # Analyses Setup
    # =============================================================================
def setup_analyses(vehicle):
    
    # ------------------------------------------------------------------
    # Initialize Analyses
    # ------------------------------------------------------------------
    analyses = SUAVE.Analyses.Vehicle()
    
    # ------------------------------------------------------------------
    # Weights Analysis
    # ------------------------------------------------------------------
    weights = SUAVE.Analyses.Weights.Weights_Zero()
    weights.vehicle = vehicle
    analyses.append(weights)
    
    # ------------------------------------------------------------------
    # Aerodynamics Analysis (Fidelity Zero)
    # ------------------------------------------------------------------
    aerodynamics = SUAVE.Analyses.Aerodynamics.Fidelity_Zero()
    aerodynamics.geometry = vehicle
    # Drag increment due to excrescences
    aerodynamics.settings.drag_coefficient_increment = 0.4 * vehicle.excrescence_area / max(vehicle.reference_area, 1e-6)
    analyses.append(aerodynamics)
    
    # ------------------------------------------------------------------
    # Energy Analysis
    # ------------------------------------------------------------------
    energy = SUAVE.Analyses.Energy.Energy()
    if hasattr(vehicle, 'network'):
        energy.network = vehicle.network
    analyses.append(energy)
    
    # ------------------------------------------------------------------
    # Planet Analysis
    # ------------------------------------------------------------------
    planet = SUAVE.Analyses.Planets.Planet()
    analyses.append(planet)
    
    # ------------------------------------------------------------------
    # Atmosphere Analysis
    # ------------------------------------------------------------------
    atmosphere = SUAVE.Analyses.Atmospheric.US_Standard_1976()
    atmosphere.features.planet = planet.features
    analyses.append(atmosphere)
    
    return analyses

# =============================================================================
# Mission 
# =============================================================================
def setup_mission(vehicle, analyses):

    # ------------------------------------------------------------------
    # Initialize the Mission
    # ------------------------------------------------------------------
    mission = SUAVE.Analyses.Mission.Sequential_Segments()
    mission.tag = 'ebeex_mission'

    # unpack Segments module
    Segments = SUAVE.Analyses.Mission.Segments

    # base segment
    base_segment = Segments.Segment()
    base_segment.state.numerics.number_control_points = 8
    base_segment.process.initialize.initialize_battery  = SUAVE.Methods.Missions.Segments.Common.Energy.initialize_battery
    base_segment.process.iterate.conditions.planet_position = SUAVE.Methods.skip
    base_segment.process.iterate.conditions.stability = SUAVE.Methods.skip
    base_segment.process.finalize.post_process.stability = SUAVE.Methods.skip
    ones_row = base_segment.state.ones_row

    # ------------------------------------------------------------------
    # Climb Segment
    # ------------------------------------------------------------------
    climb_segment = Segments.Climb.Constant_Speed_Constant_Rate(base_segment)
    climb_segment.tag = 'climb'
    climb_segment.analyses.extend(analyses)
    climb_segment.air_speed = 25. * Units.meter / Units.second   # ~90 km/h
    climb_segment.altitude_end = 300. * Units.meter
    climb_segment.climb_rate = 3.0  # m/s
    mission.append_segment(climb_segment)

    # ------------------------------------------------------------------
    # Cruise Segment
    # ------------------------------------------------------------------
    cruise_segment = Segments.Cruise.Constant_Speed_Constant_Altitude(base_segment)
    cruise_segment.tag = 'cruise'
    cruise_segment.analyses.extend(analyses)
    cruise_segment.air_speed = 25. * Units.meter / Units.second   # ~90 km/h
    cruise_segment.distance = 20.0 * Units.km
    mission.append_segment(cruise_segment)

    # ------------------------------------------------------------------
    # Descent Segment
    # ------------------------------------------------------------------
    descent_segment = Segments.Descent.Constant_Speed_Constant_Rate(base_segment)
    descent_segment.tag = 'descent'
    descent_segment.analyses.extend(analyses)
    descent_segment.air_speed = 25. * Units.meter / Units.second
    descent_segment.altitude_end = 0.0
    descent_segment.descent_rate = 2.0  # m/s
    mission.append_segment(descent_segment)

    return mission

# ----------------------------------------------------------------------------------------------------------------------
#   Plots
# ----------------------------------------------------------------------------------------------------------------------

def make_plots(results):
    
    plot_flight_conditions(results)

    plot_aerodynamic_coefficients(results)
    
    plot_battery_pack_conditions(results)
    
    plot_lift_cruise_network(results)

if __name__ == '__main__':
    main()
    plt.show()
