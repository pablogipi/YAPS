#include <UT/UT_DSOVersion.h>

#include <UT/UT_BoundingBox.h>
#include <UT/UT_Interrupt.h>
#include <UT/UT_Vector3.h>
#include <UT/UT_Vector4.h>
#include <UT/UT_Interrupt.h>
//#include <UT/UT_AutoInterrupt.h>

#include <GA/GA_Stat.h>

#include <GU/GU_Detail.h>
#include <GU/GU_PrimMesh.h>
#include <GU/GU_PrimPoly.h>
#include <GU/GU_RayIntersect.h>

#include <GEO/GEO_PrimPart.h>

#include <GOP/GOP_Manager.h>

#include <PRM/PRM_Include.h>

#include <OP/OP_Director.h>
#include <OP/OP_Operator.h>
#include <OP/OP_OperatorTable.h>
#include <OP/OP_Caller.h>

#include "SOP_Phenomenon.h"

#include "profile.h"

using pgp::Profile;

//#define DEBUG 1

// Register new operator
void
newSopOperator(OP_OperatorTable *table)
{
    table->addOperator(new OP_Operator("pgp_phenomenon",
                "Phenomenon",
                SOP_Phenomenon::myConstructor,
                SOP_Phenomenon::myTemplateList,
                1,	// Min required sources
                3,	// Maximum sources
                0));
    const char *version =  "0.0.4";
    cout << endl << endl << "Phenomenon version: " << version << endl;
    cout << "Compiled on: " << BUILDSTAMP << endl;
}

// Number of parameters:
const int   SOP_Phenomenon::NUMPARM = 15;
// Version
const char  *SOP_Phenomenon::m_version = "0.0.4";

//
// Parameters names
//
// Top layer
PRM_Name 
SOP_Phenomenon::m_names[] = {
    PRM_Name("start",	    "Start Frame"),
    PRM_Name("substeps",    "Substeps"),
};

PRM_Name SOP_Phenomenon::m_simSwitcher_names = "sim_switcher";

// Emitter tab
PRM_Name 
SOP_Phenomenon::m_emitters_names[] = {
    PRM_Name("randomEmit",  "Random Emission"),
    PRM_Name("birthType",   "Birth Type"),
    PRM_Name("birth",	    "Birth Rate"),
    PRM_Name("life",        "Life Expectancy"),
    PRM_Name("lifevar",     "Life Variance"),
    PRM_Name("inheritvel",  "Inherit Velocity"),
    PRM_Name("vel",         "Add Velocity"),
    PRM_Name("var",         "Variance"),
};

// Colliders tab
PRM_Name 
SOP_Phenomenon::m_colliders_names[] = {
};

// Fields tab
PRM_Name 
SOP_Phenomenon::m_fields_names[] = {
};

// Simulation tab
PRM_Name 
SOP_Phenomenon::m_simulation_names[] = {
    PRM_Name("gravity",         "Gravity"),
    PRM_Name("useground",       "Use Ground"),
    PRM_Name("groundheight",    "Ground Height"),
    PRM_Name("groundbehaviour", "Collision Behaviour"),
    PRM_Name("groundroughness", "Roughness"),
    PRM_Name("groundbounciness", "Bounciness"),
    PRM_Name("groundfriction", "Friction"),
    PRM_Name("usedomain",       "Use Domain"),
    PRM_Name("domaincenter",    "Center"),
    PRM_Name("domainrotate",    "Rotate"),
    PRM_Name("domainsize",      "Size"),
    PRM_Name("domainx",         "+X"),
    PRM_Name("domainnegx",      "-X"),
    PRM_Name("domainy",         "+Y"),
    PRM_Name("domainnegy",      "-Y"),
    PRM_Name("domainz",         "+Z"),
    PRM_Name("domainnegz",      "-Z"),
    PRM_Name("domainbehaviour", "Collision Behaviour"),
    PRM_Name("domainroughness", "Roughness"),
    PRM_Name("domainbounciness", "Bounciness"),
    PRM_Name("domainfriction", "Friction"),
};

// Solver tab
PRM_Name 
SOP_Phenomenon::m_solver_names[] = {
    PRM_Name("seed",         "Seed"),
    PRM_Name("ignoremass",   "Ignore Mass"),
    PRM_Name("mass",         "Mass"),
    PRM_Name("ignoredrag",   "Ignore Drag"),
    PRM_Name("drag",         "Drag"),
    PRM_Name("goalvel",      "Goal Velocity"),
    PRM_Name("maxparticles", "Max # of Particles"),
    PRM_Name("debug",        "Debug"),
};

// Attributes tab
PRM_Name 
SOP_Phenomenon::m_attributes_names[] = {
    PRM_Name( "attributes_switcher" ),
    PRM_Name("stateattrs",             "State Attributes"),
    PRM_Name("collisionattrs",         "Collisions Attributes"),
    PRM_Name("speed",                  "Speed"),
    PRM_Name("justBornGrp", "Just Born Group"),
};
    // CVEX tab
    PRM_Name 
    SOP_Phenomenon::m_cvex_names[] = {
    };

// Visualization tab
PRM_Name 
SOP_Phenomenon::m_visualization_names[] = {
    PRM_Name("enableguides", "Enable Guides"),
    PRM_Name("groundsize",   "Ground Size"),
    PRM_Name("grounddiv",    "Ground Divisions"),
    PRM_Name("domaindiv",    "Domain Divisions"),
};

//
// Parameters default
//
// Top layer
/// Default for vector at origin
PRM_Default 
SOP_Phenomenon::m_zeroVectorDefaults[3] = {
    PRM_Default(0, ""), 
    PRM_Default(0, ""), 
    PRM_Default(0, ""),
};

/// Default for vector at {1, 1, 1}
PRM_Default 
SOP_Phenomenon::m_oneVectorDefaults[3] = {
    PRM_Default(1, ""), 
    PRM_Default(1, ""), 
    PRM_Default(1, ""),
};

PRM_Default 
SOP_Phenomenon::m_defaults[] = {
    PRM_Default(1, "$FSTART"), // Start frame
};

// Tabs
// Number of parms per tab / Name
PRM_Default 
SOP_Phenomenon::m_simSwitcherDefaults[] = {
    PRM_Default(8, "EMITTERS"), 
    PRM_Default(0, "COLLIDERS"), 
    PRM_Default(0, "FIELDS"), 
    PRM_Default(22, "SIMULATION"), 
    PRM_Default(1, "ATTRIBUTES"), 
    PRM_Default(8, "SOLVER"), 
    PRM_Default(4, "VISUALIZATION"), 
};

// Emitter tab
PRM_Default 
SOP_Phenomenon::m_emitters_defaults[] = {
    PRM_Default(0, ""), PRM_Default(0, ""), PRM_Default(0, ""), // Add velocity
    PRM_Default(0, ""), PRM_Default(0, ""), PRM_Default(0, ""), // Variance
};

// Colliders tab
PRM_Default 
SOP_Phenomenon::m_colliders_defaults[] = {
};

// Fields tab
PRM_Default 
SOP_Phenomenon::m_fields_defaults[] = {
};

// Simulation tab
PRM_Default 
SOP_Phenomenon::m_simulation_defaults[] = {
    PRM_Default(0, ""), PRM_Default(-9.8, ""), PRM_Default(0, ""), // Gravity
    PRM_Default(0.9, ""), // Bounciness
};

// Solver tab
PRM_Default 
SOP_Phenomenon::m_solver_defaults[] = {
};

// Attributes tab
PRM_Default 
SOP_Phenomenon::m_attributes_defaults[] = {
};

PRM_Default 
SOP_Phenomenon::m_attributesSwitcherDefaults[] = {
    PRM_Default(3, "Attributes"), 
    PRM_Default(1, "Groups"), 
    PRM_Default(0, "CVEX"), 
};
    // CVEX tab
    PRM_Default 
    SOP_Phenomenon::m_cvex_defaults[] = {
    };

// Visualization tab
PRM_Default 
SOP_Phenomenon::m_visualization_defaults[] = {
};

//
// Parameters ranges
//
PRM_Range
SOP_Phenomenon::m_01R_range = PRM_Range(PRM_RANGE_RESTRICTED, 1, PRM_RANGE_UI, 10);
PRM_Range
SOP_Phenomenon::m_substeps_range = PRM_Range(PRM_RANGE_RESTRICTED, 1, PRM_RANGE_UI, 10);
PRM_Range
SOP_Phenomenon::m_life_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 10);
PRM_Range
SOP_Phenomenon::m_lifevar_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 1);
PRM_Range
SOP_Phenomenon::m_maxparticles_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 1000000);

//
// Parameters menus
//
// Birth type
PRM_Item
SOP_Phenomenon::m_birthType_menu_items[] = {
    PRM_Item("0",   "Birth per second"),
    PRM_Item("1",   "Birth per frame"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_Phenomenon::m_birthType_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_birthType_menu_items);

// debug
PRM_Item
SOP_Phenomenon::m_debug_menu_items[] = {
    PRM_Item("0",   "No Debug Info"),
    PRM_Item("1",   "Basic Simulation Info"),
    PRM_Item("2",   "Advanced Info"),
    PRM_Item("3",   "Debug"),
    PRM_Item("4",   "Profile"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_Phenomenon::m_debug_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_debug_menu_items);

// Collisions behaviour
PRM_Item
SOP_Phenomenon::m_collisionbehaviour_menu_items[] = {
    PRM_Item("0",   "No Collisions"),
    PRM_Item("1",   "Pass Through (Not implemented)"),
    PRM_Item("2",   "Kill On Colision (Not implemented)"),
    PRM_Item("3",   "Bounce (Not implemented)"),
    PRM_Item("4",   "Stick (Not Implemented)"),
    PRM_Item("5",   "Split (Not Implemented)"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_Phenomenon::m_collisionbehaviour_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_collisionbehaviour_menu_items);

    
//
// Parameters help
//
// Top layer
const char  *SOP_Phenomenon::m_start_help = "Set simulation start frame. Sim will be rest at this frame";
const char  *SOP_Phenomenon::m_substeps_help = "Simulation steps per frame. More than 1 will perform oversampling, more samples per frame";
// Emitters tab
const char  *SOP_Phenomenon::m_randomEmit_help = "Enable random point emission";
const char  *SOP_Phenomenon::m_birthType_help = "How birth rate is used: per second, or per frame";
const char  *SOP_Phenomenon::m_birth_help = "Birth rate. Number of particles to create per simulation step";
const char  *SOP_Phenomenon::m_justBornGrp_help = "Create a group called justBorn for just created particles";
const char  *SOP_Phenomenon::m_life_help = "How long thw particle will live (in seconds)";
const char  *SOP_Phenomenon::m_lifevar_help = "Particles will live the number of seconds in Life expectancy, plus or minus this number of seconds. Use 0 for no variance.";
const char  *SOP_Phenomenon::m_inheritvel_help = "Scale amount of velocity to inherit from source point";
const char  *SOP_Phenomenon::m_vel_help = "Add to inherit velocity.";
const char  *SOP_Phenomenon::m_var_help = "Add variance to inherit velocity. The node will add +/- from 0 to this number along each axis";
// Colliders tab
// Fields tab
// Simulation tab
const char  *SOP_Phenomenon::m_gravity_help         = "Simulation world gravity";
const char  *SOP_Phenomenon::m_useground_help       = "Enable generic ground collider";
const char  *SOP_Phenomenon::m_groundheight_help    = "Ground height";
const char  *SOP_Phenomenon::m_groundbehaviour_help = "Ground collision behaviour";
const char  *SOP_Phenomenon::m_groundroughness_help = "Simulates small imperfections in ground surface. Adding randomness to bounces directions. This values is a variance in degrees.";
const char  *SOP_Phenomenon::m_groundbounciness_help = "Amount of energy accumulated after collision with ground";
const char  *SOP_Phenomenon::m_groundfriction_help = "Friction between particles and the ground. This is a force against the particle motion and the collision normal";
const char  *SOP_Phenomenon::m_usedomain_help       = "Enable world domain";
const char  *SOP_Phenomenon::m_domaincenter_help    = "Simulation domain center";
const char  *SOP_Phenomenon::m_domainrotate_help    = "Simulation domain rotation";
const char  *SOP_Phenomenon::m_domainsize_help      = "Simulation domain dimensions";
const char  *SOP_Phenomenon::m_domainx_help         = "Close, calculate collisions with simulation domain X axis";
const char  *SOP_Phenomenon::m_domainnegx_help      = "Close, calculate collisions with simulation domain -X axis";
const char  *SOP_Phenomenon::m_domainy_help         = "Close, calculate collisions with simulation domain Y axis";
const char  *SOP_Phenomenon::m_domainnegy_help      = "Close, calculate collisions with simulation domain -Y axis";
const char  *SOP_Phenomenon::m_domainz_help         = "Close, calculate collisions with simulation domain Z axis";
const char  *SOP_Phenomenon::m_domainnegz_help      = "Close, calculate collisions with simulation domain -Z axis";
const char  *SOP_Phenomenon::m_domainbehaviour_help = "Domain collisions behaviour";
const char  *SOP_Phenomenon::m_domainroughness_help = "Simulates small imperfections in ground surface. Adding randomness to bounces directions. This values is a variance in degrees.";
const char  *SOP_Phenomenon::m_domainbounciness_help = "Amount of energy accumulated after collision with domain";
const char  *SOP_Phenomenon::m_domainfriction_help = "Friction between particles and the domain. This is a force against the particle motion and the collision normal";
// Attributes tab
const char  *SOP_Phenomenon::m_stateattrs_help = "Create boolean attributes that represents different particle states. Explodes pstate bitmask";
const char  *SOP_Phenomenon::m_collisionattrs_help = "Attributes with information about collision suffered by the particle, see help to know more about what information is saved";
const char  *SOP_Phenomenon::m_speed_help = "Stores velocity length/amount";
    // CVEX tab
// Solver tab
const char  *SOP_Phenomenon::m_seed_help = "Set seed for simulation. Change it to get varations for the same sim";
const char  *SOP_Phenomenon::m_ignoremass_help = "Dont use mass in dynamic calcualtions";
const char  *SOP_Phenomenon::m_mass_help = "Global mass scale. If mass attribute doesn't exists then it will assume a base mass of 1 for every particle, and this value will be effectively the particle mass.";
const char  *SOP_Phenomenon::m_ignoredrag_help = "Don't add an implicit drag into dynamic calculations. This implicit drag simulates a kind of air resist to particlemotion.";
const char  *SOP_Phenomenon::m_drag_help = "Global drag scale. If drag attribute doesn't exists then it will assume a base drag of 1 for every particle, and this value will be effectively the drag amount.";
const char  *SOP_Phenomenon::m_goalvel_help = "Bounciness and friction will affect velocities until it is smaller than this value";
const char  *SOP_Phenomenon::m_maxparticles_help = "Controls the maximum number of particles that can exist in the simulation at any given moment. A value of 0 means particles can always be birthed.";
const char  *SOP_Phenomenon::m_debug_help = "Output useful information to the console. Different levels of verbosity useful to debug simulations.";
// Visualization tab
const char  *SOP_Phenomenon::m_enableguides_help = "Enable guides geometry, like particles bbox, ground, domain, etc ...";
const char  *SOP_Phenomenon::m_groundsize_help = "Ground collider preview size";
const char  *SOP_Phenomenon::m_grounddiv_help = "Ground collider preview divisions";
const char  *SOP_Phenomenon::m_domaindiv_help = "Domain collider preview divisions";



//
// Parameters disable list
//
PRM_Conditional     SOP_Phenomenon::m_groundsize_disable("{ enableguides == 0 } { useground == 0 }");
PRM_Conditional     SOP_Phenomenon::m_grounddiv_disable ("{ enableguides == 0 } { useground == 0 }");
PRM_Conditional     SOP_Phenomenon::m_domaindiv_disable("{ enableguides == 0 } { usedomain == 0 }");
PRM_Conditional     SOP_Phenomenon::m_useground_disable("{ useground == 0 }");
PRM_Conditional     SOP_Phenomenon::m_usegroundbounce_disable("{ useground == 0 } { groundbehaviour != 3 }");
PRM_Conditional     SOP_Phenomenon::m_usedomain_disable("{ usedomain == 0 }");
PRM_Conditional     SOP_Phenomenon::m_usedomainbounce_disable("{ usedomain == 0 } { domainbehaviour != 3 }");
PRM_Conditional     SOP_Phenomenon::m_mass_disable("{ ignoremass == 1 }");
PRM_Conditional     SOP_Phenomenon::m_drag_disable("{ ignoredrag == 1 }");


//
// Parameters definitions
//
PRM_Template
SOP_Phenomenon::myTemplateList[] = {
    // Top layer
    //PRM_Template(PRM_STRING,    1, &PRMgroupName, 0, &SOP_Node::pointGroupMenu),
    PRM_Template(PRM_INT_E,    1, &m_names[0],  &m_defaults[0],  0, 0, 0, 
            0, 1, m_start_help, 0), // Start Frame
    PRM_Template(PRM_INT_E,    1, &m_names[1],  PRMoneDefaults,  0, &m_substeps_range,
            0, 0, 1, m_substeps_help, 0), // Substeps
    // Tabs
    PRM_Template(PRM_SWITCHER,	sizeof(m_simSwitcherDefaults) / sizeof(PRM_Default), &m_simSwitcher_names, m_simSwitcherDefaults),
    // Emitters parameters
        PRM_Template(PRM_TOGGLE, 1, &m_emitters_names[0],  PRMzeroDefaults,  0, 0, 0, 0, 1, m_randomEmit_help, 0), // Random Emission
        PRM_Template(PRM_INT,    1, &m_emitters_names[1],  PRMoneDefaults,  &m_birthType_menu, 0, 0, 0, 1, m_birthType_help, 0), // Birth Type
        PRM_Template(PRM_INT,    1, &m_emitters_names[2],  PRMtenDefaults,  0, 0, 0, 0, 1, m_birth_help, 0), // Birth Rate
        PRM_Template(PRM_FLT,    1, &m_emitters_names[3],  PRMtenDefaults, 0, &m_life_range, 0, 0, 1, m_life_help, 0), // Life
        PRM_Template(PRM_FLT,    1, &m_emitters_names[4],  PRMzeroDefaults, 0, &m_lifevar_range, 0, 0, 1, m_lifevar_help, 0), // Life variance
        PRM_Template(PRM_FLT,    1, &m_emitters_names[5], PRMoneDefaults, 0, 0, 0, 0, 1, m_inheritvel_help, 0), // Inherit Velocity
        PRM_Template(PRM_XYZ,    3, &m_emitters_names[6], m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_vel_help, 0), // Add Velocity
        PRM_Template(PRM_XYZ,    3, &m_emitters_names[7], m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_var_help, 0), // Variance
    // Colliders parameters
    // Fields parameters
    // Simulation parameters
        PRM_Template(PRM_DIRECTION,     3, &m_simulation_names[0], &m_simulation_defaults[0], 0, 0, 0, 0, 1, m_gravity_help, 0), // Gravity
        PRM_Template(PRM_SEPARATOR),    // Separator
        PRM_Template(PRM_TOGGLE_E,      1, &m_simulation_names[1], PRMzeroDefaults, 0, 0, 0, 0, 1, m_useground_help, 0), // Use Ground
        PRM_Template(PRM_FLT,           1, &m_simulation_names[2], PRMzeroDefaults, 0, &PRMdistRange, 0, 0, 1, m_groundheight_help, &m_useground_disable), // Ground Height
        PRM_Template(PRM_ORD_E,         1, &m_simulation_names[3], PRMthreeDefaults, &m_collisionbehaviour_menu, 0, 0, 0, 1,
                m_groundbehaviour_help, &m_useground_disable), // Ground Behaviour
        PRM_Template(PRM_FLT,           1, &m_simulation_names[4], PRMzeroDefaults, 0, &PRMrolloffRange, 0, 0, 1, m_groundroughness_help, &m_usegroundbounce_disable), // Ground Roughness
        PRM_Template(PRM_FLT,           1, &m_simulation_names[5], &m_simulation_defaults[3], 0, &PRMunitRange, 0, 0, 1, m_groundbounciness_help, &m_usegroundbounce_disable), // Ground Bounciness
        PRM_Template(PRM_FLT,           1, &m_simulation_names[6], PRMzeroDefaults, 0, &PRMunitRange, 0, 0, 1, m_groundfriction_help, &m_usegroundbounce_disable), // Ground Friction
        PRM_Template(PRM_TOGGLE_E,      1, &m_simulation_names[7], PRMzeroDefaults, 0, 0, 0, 0, 1, m_usedomain_help, 0), // Use Domain
        PRM_Template(PRM_XYZ,           3, &m_simulation_names[8], m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_domaincenter_help, &m_usedomain_disable), // Domain Origin
        PRM_Template(PRM_XYZ,           3, &m_simulation_names[9], m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_domainrotate_help, &m_usedomain_disable), // Domain Rotate
        PRM_Template(PRM_XYZ,           3, &m_simulation_names[10], m_oneVectorDefaults, 0, 0, 0, 0, 1, m_domainsize_help, &m_usedomain_disable), // Domain Size
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_names[11], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainx_help, &m_usedomain_disable), // +X
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_names[12], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainnegx_help, &m_usedomain_disable), // -X
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_names[13], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainy_help, &m_usedomain_disable), // +Y
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_names[14], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainnegy_help, &m_usedomain_disable), // -Y
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_names[15], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainz_help, &m_usedomain_disable), // +Z
        PRM_Template(PRM_TOGGLE_E,      1, &m_simulation_names[16], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainnegz_help, &m_usedomain_disable), // -Z
        PRM_Template(PRM_ORD_E,         1, &m_simulation_names[17], PRMthreeDefaults, &m_collisionbehaviour_menu, 0, 0, 0, 1,
                m_domainbehaviour_help, &m_usedomain_disable), // Ground Behaviour
        PRM_Template(PRM_FLT,           1, &m_simulation_names[18], PRMzeroDefaults, 0, &PRMrolloffRange, 0, 0, 1, m_domainroughness_help, &m_usedomainbounce_disable), // Domain Roughness
        PRM_Template(PRM_FLT,           1, &m_simulation_names[19], &m_simulation_defaults[3], 0, &PRMunitRange, 0, 0, 1, m_domainbounciness_help, &m_usedomainbounce_disable), // Domain Bounciness
        PRM_Template(PRM_FLT,           1, &m_simulation_names[20], PRMzeroDefaults, 0, &PRMunitRange, 0, 0, 1, m_domainfriction_help, &m_usedomainbounce_disable), // Domain Friction
    // Attributes tab
        PRM_Template(PRM_SWITCHER,	sizeof(m_attributesSwitcherDefaults) / sizeof(PRM_Default), &m_attributes_names[0], m_attributesSwitcherDefaults),
        PRM_Template(PRM_TOGGLE_E,      1, &m_attributes_names[1], PRMzeroDefaults, 0, 0, 0, 0, 1, m_stateattrs_help, 0), // State attributes
        PRM_Template(PRM_TOGGLE_E,      1, &m_attributes_names[2], PRMzeroDefaults, 0, 0, 0, 0, 1, m_collisionattrs_help, 0), // Collision attributes
        PRM_Template(PRM_TOGGLE_E,      1, &m_attributes_names[3], PRMzeroDefaults, 0, 0, 0, 0, 1, m_speed_help, 0), // Speed attribute
        PRM_Template(PRM_TOGGLE_E, 1, &m_attributes_names[4],  PRMzeroDefaults, 0, 0, 0, 0, 1, m_justBornGrp_help, 0), // Create Just Born Group
        // CVEX parameters
    // Solver parameters
        PRM_Template(PRM_INT,           1, &m_solver_names[0],  PRMzeroDefaults, 0, 0,0, 0, 1, m_seed_help, 0), // Seed
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[1], PRMzeroDefaults, 0, 0, 0, 0, 1, m_ignoremass_help, 0), // Ignore mass
        PRM_Template(PRM_FLT,           1, &m_solver_names[2], PRMoneDefaults, 0, &PRMtoleranceRange, 0, 0, 1, m_mass_help, &m_mass_disable), // Mass
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[3], PRMoneDefaults, 0, 0, 0, 0, 1, m_ignoredrag_help, 0), // Ignore drag
        PRM_Template(PRM_FLT,           1, &m_solver_names[4], PRMpointOneDefaults, 0, &PRMtoleranceRange, 0, 0, 1, m_drag_help, &m_drag_disable), // Drag
        PRM_Template(PRM_FLT,           1, &m_solver_names[5],  PRMpointOneDefaults,  0, &PRMtoleranceRange, 0, 0, 1, m_goalvel_help, 0), // Goal velocity
        PRM_Template(PRM_INT,           1, &m_solver_names[6],  PRMzeroDefaults,  0, &m_maxparticles_range, 0, 0, 1, m_maxparticles_help, 0), // Max # of particles
        PRM_Template(PRM_ORD_E,         1, &m_solver_names[7],  PRMzeroDefaults,  &m_debug_menu, &m_maxparticles_range, 0, 0, 1, m_debug_help, 0), // Debug
    // Visualization parameters
        PRM_Template(PRM_TOGGLE_E, 1, &m_visualization_names[0],  PRMoneDefaults,  NULL,
                0, 0, 0, 1, m_enableguides_help, 0), // Enable guides
        PRM_Template(PRM_INT_E, 1, &m_visualization_names[1],  PRMtenDefaults,  0,
                &PRMdivisionRange, 0, 0, 1, m_groundsize_help, &m_groundsize_disable), // Ground size
        PRM_Template(PRM_INT_E, 1, &m_visualization_names[2],  PRMfiveDefaults,  0,
                &PRMrulerRange, 0, 0, 1, m_grounddiv_help, &m_grounddiv_disable), // Ground divisions
        PRM_Template(PRM_INT_E, 1, &m_visualization_names[3],  PRMthreeDefaults,  0,
                &PRMrulerRange, 0, 0, 1, m_domaindiv_help, &m_domaindiv_disable), // Domain divisions
    PRM_Template(),
};

// Lists of parameters names that force some kind of reset or update in the
// operator
// Parameters that resets the particle system
const char       *SOP_Phenomenon::resetSystemParmsNames[] = {
    "start", 
    "substeps",
    "gravity",
    "useground",
    "groundheight",
    "groundbehaviour",
    "groundroughness",
    "groundbounciness",
    "groundfriction",
    "usedomain",
    "domaincenter",
    "domainrotate",
    "domainsize",
    "domainx",
    "domainnegx",
    "domainy",
    "domainnegy",
    "domainz",
    "domainnegz",
    "domainbehaviour",
    "domainroughness",
    "domainbounciness",
    "domainfriction",
    "stateattrs",
    "collisionattrs",
    "speed",
    "justBornGrp",
    "seed",
    "ignoremass",
    "mass",
    "ignoredrag",
    "drag",
    "maxparticles",
    "debug",
};
const uint       SOP_Phenomenon::resetSystemParmsN = 5;
// Parameters that resets visualization
const char       *SOP_Phenomenon::resetVisualizationParmsNames[] = {
    "enableguides",
    "groundsize",
    "grounddiv",
    "domaindiv",
};
const uint       SOP_Phenomenon::resetVisualizationParmsN = 0;

int *
SOP_Phenomenon::m_offsets = 0;

// Just born group name:
const char  *SOP_Phenomenon::m_justBornGrpName = "justBorn";




OP_Node *
SOP_Phenomenon::myConstructor(OP_Network *net, const char *name, OP_Operator *op)
{
    return new SOP_Phenomenon(net, name, op);
}

SOP_Phenomenon::SOP_Phenomenon(OP_Network *net, const char *name, OP_Operator *op)
: SOP_Node(net, name, op), 
    resetSystemParms(resetSystemParmsNames), resetVisualizationParms(resetVisualizationParmsNames),
    m_timer(0), m_xformOrder(UT_XformOrder::SRT), m_groundN(0.0, 1.0, 0.0)
{
    // Make sure that our offsets are allocated.  Here we allow up to 32
    // parameters, no harm in over allocating.  The definition for this
    // function is in OP/OP_Parameters.h
    if (!m_offsets)
        m_offsets = allocIndirect(32);

    // Now, flag that nothing has been built yet...
    m_v_h.clear();
    m_id_h.clear();
    m_age_h.clear();
    m_life_h.clear();
    m_sourcev_h.clear();
    m_state_h.clear();
    m_born_h.clear();
    m_stuck_h.clear();
    m_collided_h.clear();
    m_split_h.clear();
    m_hascollided_h.clear();
    m_colN_h.clear();
    m_speed_h.clear();

    // Init some pointers:
    m_pJustBornGrp    = 0;
    m_pSourceGrp      = 0;
    m_pSourceGdp      = 0;
    m_pCollider       = 0;
    m_pParticleSystem = 0;

    // Init some strings
#if UT_MAJOR_VERSION_INT >= 13
    resetSystemParms.setCapacity(resetSystemParmsN);
    resetVisualizationParms.setCapacity(resetVisualizationParmsN);
#else
    resetSystemParms.resize(resetSystemParmsN);
    resetVisualizationParms.resize(resetVisualizationParmsN);
#endif


    // Domain transforms
    m_domainXform.identity();
    m_domainInverseXform.identity();
    m_domainNoScaleXform.identity();
    m_domainNoScaleInverseXform.identity();
    m_domainOnlyRotXform.identity();
    m_domainOnlyRotInverseXform.identity();

    // Do some fancy stuff
#if UT_MAJOR_VERSION_INT >= 13
    op->setIconName("DOP_popsolver");
#else
    op->setIconName("DOP_popobject");
#endif
    mySopFlags.setNeedGuide1(true);
    mySopFlags.setNeedGuide2(true);
}

SOP_Phenomenon::~SOP_Phenomenon() 
{
    if (m_timer != 0)
        delete m_timer;
}


unsigned
SOP_Phenomenon::disableParms()
{
    return 0;
}


OP_ERROR
SOP_Phenomenon::cookInputGroups(OP_Context &context, int alone) 
{
    // If we are called by the handle, then "alone" equals 1.  In that
    // case, we have to lock the inputs oursevles, and unlock them
    // before exiting this method.
    if (alone) if (lockInputs(context) >= UT_ERROR_ABORT) return error();

    // The "gdp" variable is only available if we are called from the SOP
    // itself.  So, if we are called by a handle, we have to get the
    // geometry oursevles.
    GU_Detail	*pgdp = alone ? (GU_Detail *)inputGeo(0, context) : gdp;

    m_pSourceGrp = 0;

    // If the group string is not null, then we try to parse the group.
    if (m_sourceGrpName_prm.isstring())
    {
        m_pSourceGrp = parsePointGroups((const char *)m_sourceGrpName_prm, pgdp);

        // If the group is not valid, then the group string is invalid
        // as well.  Thus, we add an error to this SOP.
        if (!m_pSourceGrp)
        {
            addError(SOP_ERR_BADGROUP, m_sourceGrpName_prm);
        }
        else if (!alone)
        {
            // If the parsed group is valid, then we want to highlight
            // only the group.  The second argument of "1" means that
            // we want the selection to have the same type as our group.
            select(*(GA_Group *)m_pSourceGrp, 1);
        }
    }
    else if (!alone)
    {
        // If no group string is specified, then we operate on the entire
        // geometry, so we highlight every point for this SOP.
        select(GU_SPoint);
    }

    // This is where we notify our handles (if any) if the inputs have changed.
    checkInputChanged(0, -1, myDetailGroupPair, pgdp, m_pSourceGrp);

    // If we are called by the handles, then we have to unlock our inputs.
    if (alone)
    {
        destroyAdhocGroups();
        unlockInputs();
    }

    return error();
}


void
SOP_Phenomenon::birthParticle(double sampleTime)
{
    UT_Vector3          particlev(0.0, 0.0, 0.0);

//#ifdef DEBUG
    //cout << "Birth particle ..." << endl;
//#endif
    // Check current number od particles is less than maximum, otherwise leave this function
    if ((m_pParticleSystem->getNumParticles() < m_maxparticles_prm) || (m_maxparticles_prm == 0))
    {

        // Birth particle and select source point
        // Strictly speaking, we should be using mySource->getPointMap() for the
        // initial invalid point, but mySource may be NULL.
        GA_Offset srcptoff = GA_INVALID_OFFSET;
        GA_Offset vtxoff = m_pParticleSystem->giveBirth();
        if (m_pSourceGdp)
        {
            if (m_sourceNum >= m_pSourceGdp->getPointMap().indexSize())
                m_sourceNum = 0;
            if (m_pSourceGdp->getPointMap().indexSize() > 0) // No points in the input
                srcptoff = m_pSourceGdp->pointOffset(m_sourceNum);
            m_sourceNum++; // Move on to the next source point...
        }
        // Init particle
        //cout << "DEBUG" << endl;
        //cout << "Number of points in system: " << gdp->getNumPoints() << endl;
        //cout << "Vertex offset: " << vtxoff << endl;
        //cout << "DEBUG" << endl;
        // XXX: For soem reason if the node is locked and then unlocked it
        // crashes here, just check number of particle before doing that
        if(!gdp->getNumPoints())
            return;
        GA_Offset ptoff = gdp->vertexPoint(vtxoff);
        if (GAisValid(srcptoff))
        {
            gdp->setPos3(ptoff, m_pSourceGdp->getPos3(srcptoff));
            if (m_sourcev_h.isValid())
            {
                particlev = m_sourcev_h.get(srcptoff);
                particlev *= m_inheritvel_prm;
                //m_v_h.set(ptoff, m_sourcev_h.get(srcptoff) * m_inheritvel_prm);
            }
            else
                particlev = UT_Vector3(0, 0, 0);
                //m_v_h.set(ptoff, UT_Vector3(0, 0, 0));

            particlev += UT_Vector3(m_vel_prm[0], m_vel_prm[1], m_vel_prm[2]);
            particlev += UT_Vector3(SYSfastRandomZero(m_seed) * 2 * m_var_prm[0],
                        SYSfastRandomZero(m_seed) * 2 * m_var_prm[1],
                        SYSfastRandomZero(m_seed) * 2 * m_var_prm[2]);
        }
        else
        {
            gdp->setPos3(ptoff, drand48()-.5, drand48()-.5, drand48()-.5);
        }

        //cout << "DEBUG" << endl;

        // Init attributes:
        // id
        m_id_h.set(ptoff, m_particleIndexIt++);
        // Velocity
        m_v_h.set(ptoff, particlev);
        // Age
        m_age_h.set(ptoff, 0.0);
        // Life
        m_life_h.set(ptoff, SYSmax(m_life_prm + (SYSfastRandomZero(m_seed) * 2 * m_lifevar_prm), 0.0));
        // State
        char state = MOVING | BIRTH;
        m_state_h.set(ptoff, state);
        // Put particle in justBorn group if needed
        if (m_justBornGrp_prm)
            m_pJustBornGrp->addOffset(ptoff);
    }
}

/// DEPRECATED
int
SOP_Phenomenon::moveParticle(GA_Offset ptoff, const UT_Vector3 &vel, double sampleTime)
{
    // Update life
    //fpreal32 age = m_age_h.get(ptoff);
    //fpreal32 life = m_life_h.get(ptoff);
    //age += m_tinc;
    //m_age_h.set(ptoff, age); // Store back in point
    //if (age >= life)
        //return 0;               // The particle should die!


    // Update vel
    // Adjust the velocity (based on the force) - of course, the multiplies
    // can be pulled out of the loop...
    //UT_Vector3 vel = m_v_h.get(ptoff);
    //vel += m_tinc * force;
    m_v_h.set(ptoff, vel);


    //
    // Evaluate collisions
    //
/*
 *    if (m_pCollider)
 *    {
 *        UT_Vector3 dir = vel * tinc;
 *
 *        // here, we only allow hits within the length of the velocity vector
 *        GU_RayInfo info(dir.normalize());
 *
 *        UT_Vector3 start = gdp->getPos3(ptoff);
 *        if (m_pCollider->sendRay(start, dir, info) > 0)
 *            return 0;	// We hit something, so kill the particle
 *    }
 */

    //
    // Update position
    //
    UT_Vector3 pos = gdp->getPos3(ptoff);
    pos += m_tinc * vel;
    gdp->setPos3(ptoff, pos);


    return 1;
}

void
SOP_Phenomenon::timeStep(double sampleTime)
{
    int		        i;
    double              nbirth=0;
    float               nbirthFloat;
    //GEO_ParticleVertex	*pvtx, *next = 0;

    // Initialise data for time step
    initTimeStep();

    // Get number of particle to birth in this sample
    /*nbirth = prm_birthType ? (prm_birth / (chman->getSamplesPerSec())) : prm_birth;*/
    nbirthFloat = m_birthType_prm ? m_birth_prm : ((float)m_birth_prm / (float)(chman->getSamplesPerSec())) ;
    /*carryOnParticle = floor(nbirthFloat * 100000.0f) / 100000.0f;*/
    if (!m_birthType_prm) // Emission per second
    {
        m_carryOnParticle += modf(nbirthFloat, &nbirth);
        if (m_carryOnParticle >= 1)
        {
            nbirth ++;
            m_carryOnParticle = 0;
        }
    }
    else // Emission per frame
    {
        nbirth = (double)nbirthFloat;
    }

    if (error() >= UT_ERROR_ABORT)
        return;

    //
    // Birth particles
    //
    if(m_debug_prm > 2)
    {
        cout << "\t\tEmit particles ..." << endl;
        cout << "\t\t\tEmit " << nbirth << " particles" << endl;
        cout << "\t\t\tCarry on " << m_carryOnParticle << " particles" << endl;
    }
    for (i = 0; i < nbirth; i++)
        birthParticle(sampleTime);

    
    

    //
    // Process particles
    //
    if(m_debug_prm > 2)
    {
        cout << "\t\tProcess particles ..." << endl;
    }
    // TODO: Pass this loop to multi threading
    for (GA_Index i = 0; i < m_pParticleSystem->getNumParticles(); i++)
    {
        GA_Offset ptOffset = m_pParticleSystem->vertexPoint(i);
        ParticleProperties properties;
        updateParticleProperties(properties, ptOffset);

        //
        // Age, life and death
        //
        if (properties.age >= properties.life)
        {
            m_pParticleSystem->deadParticle(i); // The particle should die!
            properties.state |= DEATH;
            updateParticleAttributes(properties, ptOffset);
            continue;
        }
        if((properties.state & BIRTH) == BIRTH && properties.age > (m_tinc * 1.1))
        {
            properties.state &= ~BIRTH; 
        }
        //if((properties.state & BIRTH) == BIRTH)
            //cout << "Particle " << i << " is just born" << endl;

        //
        // Update forces and velocities from fields
        //
        if ((properties.state & MOVING) == MOVING)
        {
            // Assign world gravity
            properties.force.assign(m_gravity_prm[0], m_gravity_prm[1], m_gravity_prm[2]);
            properties.vel += m_tinc * properties.force;
        }

        //
        // Advect particles
        //
        if ((properties.state & MOVING) == MOVING)
        {
            properties.pos += m_tinc * properties.vel;
        }

        //
        // Collisions
        //
        bool hasCollided = false; // Is already collided with something
        if ((properties.state & MOVING) == MOVING)
        {
            // Ground
            if(!hasCollided && m_useground_prm && 
                    solveGroundCollision(properties, m_groundheight_prm))
            {
                hasCollided = true;
            }
            // Domain
            if(!hasCollided && m_usedomain_prm && solveDomainCollision(properties))
            {
                hasCollided = true;
            }
            // Collision volumes
        }


        //
        // Update attributes and state
        //
        if (hasCollided)
            properties.state |= COLLIDED;
        else
            properties.state &= ~COLLIDED; 
        if ((properties.state & DEATH) == DEATH)
            m_pParticleSystem->deadParticle(i); // The particle should die!

        updateParticleAttributes(properties, ptOffset);
    }

    //
    // Remove death particles
    //
    if(m_debug_prm > 2)
    {
        cout << "\t\tKill particles ..." << endl;
    }
    m_pParticleSystem->deleteDead();
}

/** 
 * Init particle system
 * Reset GDP and all local data related to the particle system itself.
 */
    void
SOP_Phenomenon::initSystem()
{
//#ifdef DEBUG
    //cout << "Init particle system ..." << endl;
//#endif
    UT_String	 grp_name;

    // Init particle system GDP
    if (!gdp) gdp = new GU_Detail;
    gdp->clearAndDestroy();

    // Init GDP
    m_sourceNum = 0;
    gdp->clearAndDestroy();
    m_pParticleSystem = (GEO_PrimParticle *)gdp->appendPrimitive(GEO_PRIMPART);
    m_pParticleSystem->clearAndDestroy();

    // Init internal data:
    m_particleIndexIt = 0;

    // Particles attributes
    m_id_h = GA_RWHandleI(gdp->addIntTuple(GA_ATTRIB_POINT, "id", 1));
    m_v_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, "v", 3));
    if (m_v_h.isValid())
        m_v_h.getAttribute()->setTypeInfo(GA_TYPE_VECTOR);
    m_life_h = GA_RWHandleF(gdp->addFloatTuple(GA_ATTRIB_POINT, "life", 1));
    m_age_h = GA_RWHandleF(gdp->addFloatTuple(GA_ATTRIB_POINT, "age", 1));
    m_state_h = GA_RWHandleI(gdp->addIntTuple(GA_ATTRIB_POINT, "pstate", 1, GA_Defaults(0), 0, 0, GA_STORE_INT8));
    // States
    if(m_stateattrs_prm)
    {
        m_born_h = GA_RWHandleI(gdp->addIntTuple(
                    GA_ATTRIB_POINT, "born", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
        m_dead_h = GA_RWHandleI(gdp->addIntTuple(
                    GA_ATTRIB_POINT, "dead", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
        m_stuck_h = GA_RWHandleI(gdp->addIntTuple(
                    GA_ATTRIB_POINT, "stuck", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
        m_collided_h = GA_RWHandleI(gdp->addIntTuple(
                    GA_ATTRIB_POINT, "collided", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
        m_split_h = GA_RWHandleI(gdp->addIntTuple(
                    GA_ATTRIB_POINT, "split", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
    }
    // Collision
    if(m_collisionattrs_prm)
    {
        if(!m_stateattrs_prm)
            m_collided_h = GA_RWHandleI(gdp->addIntTuple(
                        GA_ATTRIB_POINT, "collided", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
        m_hascollided_h = GA_RWHandleI(gdp->addIntTuple(
                    GA_ATTRIB_POINT, "hascollided", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
        m_colN_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, "colN", 3));
        if (m_colN_h.isValid())
            m_colN_h.getAttribute()->setTypeInfo(GA_TYPE_NORMAL);
    }
    // Misc
    if(m_speed_prm)
        m_speed_h = GA_RWHandleF(gdp->addFloatTuple(GA_ATTRIB_POINT, "speed", 1));


    if (m_justBornGrp_prm)
    {
        if (gdp->findPointGroup(m_justBornGrpName) == 0)
            m_pJustBornGrp = gdp->newPointGroup(m_justBornGrpName, false);
    }
    else
    {
        m_pJustBornGrp = gdp->findPointGroup(m_justBornGrpName);
        if(m_pJustBornGrp != 0)
        {
            m_pJustBornGrp->clear();
            gdp->destroyPointGroup(m_justBornGrpName);
            m_pJustBornGrp = 0;
        }
    }

    m_carryOnParticle = 0;
}

OP_ERROR
SOP_Phenomenon::cookMySop(OP_Context &context)
{
    double       currframe;
    const        GU_Detail	*collision;
    /// Inputs changed flags
    bool         changed0, changed1/*, changed2*/;
    ResetFlags   parmsdirty;
    bool         useSourceCopy=false;
    bool         updateSourceAttrs=false;
    /// Control user interruptions
    UT_Interrupt *pBoss = UTgetInterrupt();
    int          opId;


//#ifdef DEBUG
    //cout << "Init cook ..." << endl;
//#endif

    // Before we do anything, we must lock our inputs.  Before returning,
    //	we have to make sure that the inputs get unlocked.
    if (lockInputs(context) >= UT_ERROR_ABORT)
        return error();

    // Update parameters:
    m_parmsdirty = updateParametersValues(m_now);

    // Get current time and init
    // Now, indicate that we are time dependent (i.e. have to cook every
    //	time the current frame changes).
    OP_Node::flags().setTimeDep(1);

    // Grab channel manager to get time info
    chman = OPgetDirector()->getChannelManager();
    // Current time, frame and time increment
    m_now = context.getTime();
    currframe = context.getFrame();
    m_tinc = (chman->getSecsPerSample() * chman->getSampleStep()) / m_substeps_prm; 

    // Start profiler
    if(m_debug_prm == 4)
    {
        if (m_timer != 0)
            delete m_timer;
        m_timer = new Profile();
    }

    // Get domain transforms
    if(m_usedomain_prm)
    {
        m_domainXform.identity();
        m_domainInverseXform.identity();
        m_domainNoScaleXform.identity();
        m_domainNoScaleInverseXform.identity();
        m_domainOnlyRotXform.identity();
        m_domainOnlyRotInverseXform.identity();
        m_domainXform.xform(m_xformOrder, 
                m_domaincenter_prm[0], m_domaincenter_prm[1],m_domaincenter_prm[2],
                m_domainrotate_prm[0], m_domainrotate_prm[1],m_domainrotate_prm[2],
                m_domainsize_prm[0], m_domainsize_prm[1],m_domainsize_prm[2]);
        m_domainXform.invert(m_domainInverseXform);
        //m_domainInverseXform = m_domainXform;
        //m_domainInverseXform.invert();
        m_domainNoScaleXform.xform(m_xformOrder, 
                m_domaincenter_prm[0], m_domaincenter_prm[1],m_domaincenter_prm[2],
                m_domainrotate_prm[0], m_domainrotate_prm[1],m_domainrotate_prm[2],
                1.0, 1.0, 1.0);
        m_domainNoScaleXform.invert(m_domainNoScaleInverseXform);
        m_domainOnlyRotXform.xform(m_xformOrder, 
                0.0, 0.0, 0.0,
                m_domainrotate_prm[0], m_domainrotate_prm[1],m_domainrotate_prm[2],
                1.0, 1.0, 1.0);
        m_domainOnlyRotXform.invert(m_domainOnlyRotInverseXform);
    }

    //
    // Init particle system or solve it
    //
    
    //
    // Reset particle system
    //
    if (currframe <= m_start_prm || !isGdpCorrectlyInitialised() || m_parmsdirty.system)
    {
        //m_lastCookTime = m_start_prm;
        m_lastCookTime = chman->getTime(m_start_prm);
        initSystem();
        // Output simulation main settings
        if (m_debug_prm > 0 && currframe == m_start_prm)
        {
            cout << "################################################################" << endl;
            cout << "Start simulation for " << OP_Node::getName() << endl;
            cout << "Start frame/time: " << currframe << "/" << m_now << endl;
            cout << "Step increment: " <<  chman->getSampleStep() << endl;
            cout << "Time increment: " << m_tinc << endl << endl;
            // TODO: Add number of emitters, colliders and fields. If it is
            // using ground and domain
        }
        if(m_debug_prm == 4)
            m_timer->addTiming("Reset simulation");
    }
    //
    // Solve particle system
    //

    //
    // Rebuilds particle solving loop
    //
//#ifdef DEBUG
    //cout << endl << "------------------------------" << endl;
    //cout << "Do particle system solve from " << m_lastCookTime << " to " << m_now << endl;
    //cout << "Time increment: " << m_tinc << endl;
//#endif
    if(pBoss->opStart("Phenomenon starting simulation ...", 0, 0, &opId))
    {
        // This op caller is what allows op: style paths inside
        // the CVEX context to properly set up dependencies to ourselves
        // Ie, if you refer to a point cloud on another SOP, this
        // SOP needs to recook when the referred to SOP is coooked.
        OP_Caller caller(this);

        while(m_lastCookTime < m_now)
        {
            if(m_debug_prm > 1)
            {
                cout << "Start simulation step at frame/time: " << chman->getFrame(m_lastCookTime) 
                    << "/" << m_lastCookTime << endl;
            }
            // Progress and cooking interruption
            UT_AutoInterrupt        progress("Solving particles ...", pBoss);
            //UT_AutoInterrupt        progress("Solving particles ...");
            for (int sample = 0; sample < m_substeps_prm; sample++)
            {
                UT_String label;
                label.sprintf("Solving step %d", sample+1);
                UT_AutoInterrupt        stepprogress(label.buffer(), pBoss);

                if(m_debug_prm > 2)
                {
                    cout << "\tSolve substep " << sample << " at time: " << m_lastCookTime << endl;
                }
                //#ifdef DEBUG
                //cout << "\tSolve step " << sample << " at time : " << m_lastCookTime << endl;
                //#endif
                // Change context time
                context.setTime(m_lastCookTime);
                // Update parameters:
                parmsdirty = updateParametersValues(m_lastCookTime );
                // Update inputs (emitters, colliders, fields ...)
                // TODO: At the moment inputs are only update at first sample
                // Actions to take at the start of the frame. Only at the first
                // sample
                if(!sample)
                {
                    // Marks inputs geo as used
                    useInputSource(0, changed0, false);
                    useInputSource(1, changed1, false);
                    // Set up our source information...
                    if (changed0)
                    {
                        //#ifdef DEBUG
                        //cout << "Init source geo ..." << endl;
                        //#endif
                        m_pOriginalSourceGdp = inputGeo(0, context);
                        updateSourceAttrs = true;
                        if (m_pOriginalSourceGdp == 0)
                        {
                            addError(SOP_ERR_INVALID_SRC, "");
                            return error();
                        }
                    }
                    // see if we need to create a copy of the source geometry
                    if (m_randomEmit_prm)
                        useSourceCopy = true;

                    if (useSourceCopy && (m_pSourceCopyGdp.getNumPoints() == 0 || changed0))
                    {
                        //#ifdef DEBUG
                        //cout << "Copy  source geo ..." << endl;
                        //#endif
                        m_pSourceCopyGdp.clearAndDestroy();
                        // FIXME: Is not better to make a duplicate here?
                        //m_pSourceCopyGdp.copy(*m_pOriginalSourceGdp, GB_COPY_ONCE, false, true);
                        const_cast<GU_Detail*>(m_pOriginalSourceGdp)->duplicate(m_pSourceCopyGdp);
                    }

                    // Random source geo
                    if (m_randomEmit_prm)
                    {
                        m_pSourceCopyGdp.sortPointList((int)m_seed + int(m_lastCookTime * 150));
                    }

                    // Finally point source to copy if needed:
                    if(useSourceCopy)
                        m_pSourceGdp = &m_pSourceCopyGdp;
                    else
                    {
                        m_pSourceGdp = m_pOriginalSourceGdp;
                        m_pSourceCopyGdp.clearAndDestroy();
                    }

                    //
                    // Update attributes from source
                    //
                    if(updateSourceAttrs)
                    {
                        //#ifdef DEBUG
                        //cout << "Get attributes from source geo ..." << endl;
                        //#endif
                        // velocity
                        //sourceVelAttr = source->findPointAttrib("v", sizeof(UT_Vector3),
                        //GB_ATTRIB_VECTOR);
                        m_sourcev_h = GA_ROHandleV3(m_pSourceGdp->findVelocityAttribute(GA_ATTRIB_POINT));

                        // If there's no velocity, pick up the velocity from the normal
                        if (m_sourcev_h.isInvalid())
                        {
                            //sourceVelAttr = source->findPointAttrib("N", sizeof(UT_Vector3),
                            //GB_ATTRIB_VECTOR);
                            //sourceVelAttr = source->findAttribute("v", [GA_ATTRIB_POINT], 3);
                            m_sourcev_h = GA_ROHandleV3(m_pSourceGdp->findNormalAttribute(GA_ATTRIB_POINT));
                        }

                    }
                    if(stepprogress.wasInterrupted())
                        break;

                    //
                    // Setup collision object
                    //
                    if (changed1)
                    {
                        //#ifdef DEBUG
                        //cout << "Prepare collision object ..." << endl;
                        //#endif
                        collision = inputGeo(1, context);
                        if (collision)
                        {
                            m_pCollider = new GU_RayIntersect;
                            m_pCollider->init(collision);
                        }
                        else m_pCollider = 0;
                    }
                    if(stepprogress.wasInterrupted())
                        break;

                    // Grab input group and notify handlers:
                    if (cookInputGroups(context, 1) >= UT_ERROR_ABORT)
                    {
                        return error();
                    }

                }

                //
                // Simulation step
                //
                timeStep(m_lastCookTime);
                if(stepprogress.wasInterrupted())
                    break;

                // Update cooking time
                m_lastCookTime += m_tinc;

                if(m_debug_prm == 4)
                {
                    UT_String label;
                    label.sprintf("Simulation step %d", sample+1);
                    m_timer->addTiming(label.buffer());
                }

            }
            if(progress.wasInterrupted())
                break;

            if (m_pCollider) delete m_pCollider;
        }
    }
    pBoss->opEnd(opId);
//#ifdef DEBUG
    //cout << "------------------------------"  << endl << endl;
//#endif
    // Highlight all the birthed particles.  This call also clears the
    // selection at the beginning.  The argument "GU_SPoint" indicates
    // that we want a point selection.
    select(GU_SPoint);
    // Save last cook time
    //m_lastCookTime = m_now;
    context.setTime(m_now);

    if(m_debug_prm == 4)
    {
        std::string results;
        m_timer->getResultsAsString(results);
        cout << endl << "Simulation profile:" << endl;
        cout << results << endl << endl;
        delete m_timer;
        m_timer = 0;
    }

    //delete m_progress;

    unlockInputs();
    return error();
}

OP_ERROR	
SOP_Phenomenon::cookMyGuide1(OP_Context &context)
{
//#ifdef DEBUG
    //cout << "Init cook guide 1 ..." << endl;
//#endif
    // Init guide geo
    if (lockInputs(context) >= UT_ERROR_ABORT) return error();
    //float now = context.getTime();
    myGuide1->clearAndDestroy();

    // Build guide geo
    if(m_enableguides_prm)
    {
        UT_BoundingBox srcBBox;
        gdp->getBBox(&srcBBox);
        myGuide1->meshCube(2, 2, 2, srcBBox.xmin(), srcBBox.xmax(), srcBBox.ymin(), srcBBox.ymax(), 
                srcBBox.zmin(), srcBBox.zmax());
    }


    unlockInputs();
    return error();
}

OP_ERROR	
SOP_Phenomenon::cookMyGuide2(OP_Context &context)
{
//#ifdef DEBUG
    //cout << "Init cook guide 2 ..." << endl;
//#endif
    //UT_Matrix4 xform;
    // Init guide geo
    if (lockInputs(context) >= UT_ERROR_ABORT) return error();
    //float now = context.getTime();
    myGuide2->clearAndDestroy();

    if(m_enableguides_prm)
    {
        myGuide2->clearAndDestroy();
        if(m_useground_prm)
        {
            GU_Detail ground;
            ground.meshGrid(m_grounddiv_prm, m_grounddiv_prm, m_groundsize_prm, m_groundsize_prm, 
                    0, m_groundheight_prm, 0, GU_PLANE_XZ);
            myGuide2->merge(ground);
        }
        if(m_usedomain_prm)
        {
            GU_Detail domain;
            domain.meshCube(m_domaindiv_prm, m_domaindiv_prm, m_domaindiv_prm);
            if(!m_domainx_prm)
                domain.destroyPrimitiveIndex(4);
            if(!m_domainnegx_prm)
                domain.destroyPrimitiveIndex(5);
            if(!m_domainy_prm)
                domain.destroyPrimitiveIndex(2);
            if(!m_domainnegy_prm)
                domain.destroyPrimitiveIndex(3);
            if(!m_domainz_prm)
                domain.destroyPrimitiveIndex(0);
            if(!m_domainnegz_prm)
                domain.destroyPrimitiveIndex(1);

            domain.transform(m_domainXform);
            myGuide2->merge(domain);
        }
    }

    unlockInputs();
    return error();
}

const char *
SOP_Phenomenon::inputLabel(unsigned inum) const
{
    switch (inum)
    {
        case 0: return "Particle Source Geometry";
        case 1:	return "Collision Volumes";
        case 2:	return "Field Volumes";
    }
    return "Unknown source";
}

void
SOP_Phenomenon::initTimeStep()
{
    m_pJustBornGrp = gdp->findPointGroup(m_justBornGrpName);
    if(m_pJustBornGrp != 0)
    {
        m_pJustBornGrp->clear();
    }
}


ResetFlags
SOP_Phenomenon::updateParametersValues (double now)
{
    ResetFlags flags;
    // Look for parameters that forces a whole system reset
    //cout << "Entries in reset parms: " <<  resetSystemParms.entries()<< endl;
    for (int i = 0; i < resetSystemParms.entries(); i++)
    {
        //cout << "Check reset param: " <<  resetSystemParms(i)<< endl;
        if(isParmDirty(resetSystemParms(i).buffer(), now))
        {
            flags.system = true;
            //cout << "Parameter forces reset" << endl;
            //break;
        }
    }
    // Look for parameters that forces a visualization reset
    for (int i = 0; i < resetVisualizationParms.entries(); i++)
    {
        if(isParmDirty(resetVisualizationParms(i).buffer(), now))
            flags.visualization = true;
    }

    // Get parameters values:
    //GROUP(m_sourceGrpName_prm);
    // Top layer
    m_start_prm        = evalInt("start", 0, 0);
    m_substeps_prm     = evalInt("substeps", 0, 0);
    // Emitter
    m_randomEmit_prm   = evalInt("randomEmit", 0, 0);
    m_birthType_prm    = evalInt("birthType", 0, 0);
    m_birth_prm        = evalInt("birth", 0, now);
    m_justBornGrp_prm  = evalInt("justBornGrp", 0, 0);
    m_life_prm         = evalFloat("life", 0, now);
    m_lifevar_prm      = evalFloat("lifevar", 0, now);
    m_inheritvel_prm   = evalFloat("inheritvel", 0, now);
    m_vel_prm[0]       = evalFloat("vel", 0, now);
    m_vel_prm[1]       = evalFloat("vel", 1, now);
    m_vel_prm[2]       = evalFloat("vel", 2, now);
    m_var_prm[0]       = evalFloat("var", 0, now);
    m_var_prm[1]       = evalFloat("var", 1, now);
    m_var_prm[2]       = evalFloat("var", 2, now);
    // Colliders
    // Fields
    // Simulation
    m_gravity_prm[0]       = evalFloat("gravity", 0, now);
    m_gravity_prm[1]       = evalFloat("gravity", 1, now);
    m_gravity_prm[2]       = evalFloat("gravity", 2, now);
    m_useground_prm        = evalInt("useground", 0, 0);
    m_groundheight_prm     = evalFloat("groundheight", 0, now);
    m_groundbehaviour_prm  = evalInt("groundbehaviour", 0, 0);
    m_groundroughness_prm  = evalFloat("groundroughness", 0, now);
    m_groundbounciness_prm = evalFloat("groundbounciness", 0, now);
    m_groundfriction_prm   = 1 - evalFloat("groundfriction", 0, now);
    m_usedomain_prm        = evalInt("usedomain", 0, 0);
    m_domaincenter_prm[0]  = evalFloat("domaincenter", 0, now);
    m_domaincenter_prm[1]  = evalFloat("domaincenter", 1, now);
    m_domaincenter_prm[2]  = evalFloat("domaincenter", 2, now);
    m_domainrotate_prm[0]  = evalFloat("domainrotate", 0, now);
    m_domainrotate_prm[1]  = evalFloat("domainrotate", 1, now);
    m_domainrotate_prm[2]  = evalFloat("domainrotate", 2, now);
    m_domainsize_prm[0]    = evalFloat("domainsize", 0, now);
    m_domainsize_prm[1]    = evalFloat("domainsize", 1, now);
    m_domainsize_prm[2]    = evalFloat("domainsize", 2, now);
    m_domainx_prm          = evalInt("domainx", 0, 0);
    m_domainnegx_prm       = evalInt("domainnegx", 0, 0);
    m_domainy_prm          = evalInt("domainy", 0, 0);
    m_domainnegy_prm       = evalInt("domainnegy", 0, 0);
    m_domainz_prm          = evalInt("domainz", 0, 0);
    m_domainnegz_prm       = evalInt("domainnegz", 0, 0);
    m_domainbehaviour_prm  = evalInt("domainbehaviour", 0, 0);
    m_domainroughness_prm  = evalFloat("domainroughness", 0, now);
    m_domainbounciness_prm = evalFloat("domainbounciness", 0, now);
    m_domainfriction_prm   = 1 - evalFloat("domainfriction", 0, now);
    // Solver
    m_seed_prm         = evalInt("seed", 0, 0);
    m_maxparticles_prm = evalInt("maxparticles", 0, 0);
    m_goalvel_prm      = evalFloat("goalvel", 0, now);
    m_debug_prm        = evalInt("debug", 0, 0);
    // Attributes
    m_stateattrs_prm     = evalInt("stateattrs", 0, 0);
    m_collisionattrs_prm = evalInt("collisionattrs", 0, 0);
    m_speed_prm          = evalInt("speed", 0, 0);
        // CVEX
    // Visualization
    m_enableguides_prm = evalInt("enableguides", 0, 0);
    m_groundsize_prm   = evalInt("groundsize", 0, 0);
    m_grounddiv_prm    = evalInt("grounddiv", 0, 0);
    m_domaindiv_prm    = evalInt("domaindiv", 0, 0);

    return flags;
}
        
bool 
SOP_Phenomenon::isGdpCorrectlyInitialised ()
{
    GA_Stat stats;
    gdp->stat(stats);
    if(!stats.getPrimitiveCount())
        return false;
    if(!stats.getPrimitiveTypeCount("Part"))
        return false;
    if(gdp->pointAttribs().entries() < 6)
        return false;
    
    return true;
}


void 
SOP_Phenomenon::updateParticleProperties (ParticleProperties &properties, const GA_Offset ptOffset)
{
    properties.id    = m_id_h.get(ptOffset);
    properties.age   = m_age_h.get(ptOffset) + m_tinc;
    properties.life  = m_life_h.get(ptOffset);
    properties.vel   = m_v_h.get(ptOffset);
    properties.pos   = gdp->getPos3(ptOffset);
    properties.state = m_state_h.get(ptOffset);;
}

void 
SOP_Phenomenon::updateParticleAttributes (const ParticleProperties &properties, const GA_Offset ptOffset)
{
    m_age_h.set(ptOffset, properties.age);
    m_v_h.set(ptOffset, properties.vel);
    m_state_h.set(ptOffset, properties.state);
    gdp->setPos3(ptOffset, properties.pos);
    // States
    if(m_stateattrs_prm)
    {
        //if((properties.state & BIRTH) == BIRTH)
        //{
            //cout << "Particle is just born" << endl;
            //m_born_h.set(ptOffset, 1);
        //}
        //else
            //m_born_h.set(ptOffset, 0);

        m_born_h.set(ptOffset, int((properties.state & BIRTH) == BIRTH));
        //m_born_h.set(ptOffset, (properties.state & BIRTH) == BIRTH ? 1 : 0);
        m_dead_h.set(ptOffset, int((properties.state & DEATH) == DEATH));
        m_stuck_h.set(ptOffset, int((properties.state & STUCK) == STUCK));
        m_collided_h.set(ptOffset, int((properties.state & COLLIDED) == COLLIDED));
        m_split_h.set(ptOffset, int((properties.state & SPLIT) == SPLIT));
    }
    // Collision
    if(m_collisionattrs_prm)
    {
        if(!m_stateattrs_prm)
            m_collided_h.set(ptOffset, int((properties.state & COLLIDED) == COLLIDED));
        //int hascollided = m_hascollided_h.get(ptOffset);
        if(!m_hascollided_h.get(ptOffset) && (properties.state & COLLIDED) == COLLIDED)
            m_hascollided_h.set(ptOffset, 1);
        m_colN_h.set(ptOffset, properties.colN);
    }
    // Misc
    if(m_speed_prm)
        m_speed_h.set(ptOffset, properties.vel.length());
}


bool 
SOP_Phenomenon::solveGroundCollision (ParticleProperties &properties, const float groundHeight)
{
    if(m_groundbehaviour_prm == NOCOLLISION || m_groundbehaviour_prm == SPLIT)
        return false;

    // Detect collision
    if(properties.pos(1) < groundHeight)
    {
        // Do behaviour
        switch (m_groundbehaviour_prm)
        {
            case PASSTHROUGH:
                break;
            case KILL:
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                break;
            case BOUNCE:
                // Update vel and pos
                solveCollisionVel(properties.vel, m_groundN, m_groundbounciness_prm, 
                        m_groundfriction_prm, m_goalvel_prm, m_groundroughness_prm);
                properties.pos(1) = groundHeight;
                break;
            case STICK:
                // Update pos, stop particle
                properties.pos(1) = groundHeight;
                properties.vel.assign(0, 0, 0);
                properties.state |= STUCK;
                properties.state &= ~MOVING;
                break;
        }
        
        properties.colN = m_groundN;
        return true;
    }
    else
        return false;

    return false;
}

bool 
SOP_Phenomenon::solveDomainCollision (ParticleProperties &properties)
{
    if(m_domainbehaviour_prm == NOCOLLISION || m_domainbehaviour_prm == SPLIT)
        return false;
    
    // Detect collision
    UT_Vector3 inDomainPos(properties.pos * m_domainNoScaleInverseXform);
    UT_Vector3 inDomainVel(properties.pos * m_domainOnlyRotInverseXform);
    UT_Vector3 colN(0.0, 0.0, 0.0);
    bool collided = false;
    // X
    if(m_domainnegx_prm && inDomainPos(0) < -(m_domainsize_prm[0] * 0.5))
    {
        //cout << "X col" << endl;
        colN = UT_Vector3(1, 0, 0) * m_domainOnlyRotXform;
        switch (m_domainbehaviour_prm)
        {
            case PASSTHROUGH:
                properties.colN = colN;
                return true;
                break;
            case KILL:
                properties.colN = colN;
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                return true;
                break;
            case BOUNCE:
                // update vel and pos
                solveCollisionVel(properties.vel, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_goalvel_prm, m_domainroughness_prm);
                inDomainPos(0) = -(m_domainsize_prm[0] * 0.5);
                break;
            case STICK:
                // update pos, stop particle
                inDomainPos(0) = -(m_domainsize_prm[0] * 0.5);
                break;
        }
        collided = true;
    }
    if(m_domainx_prm && inDomainPos(0) > (m_domainsize_prm[0] * 0.5))
    {
        //cout << "-X col" << endl;
        colN = UT_Vector3(-1, 0, 0) * m_domainOnlyRotXform;
        switch (m_domainbehaviour_prm)
        {
            case PASSTHROUGH:
                properties.colN = colN;
                return true;
                break;
            case KILL:
                properties.colN = colN;
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                return true;
                break;
            case BOUNCE:
                // update vel and pos
                solveCollisionVel(properties.vel, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_goalvel_prm, m_domainroughness_prm);
                inDomainPos(0) = m_domainsize_prm[0] * 0.5;
                break;
            case STICK:
                // update pos, stop particle
                inDomainPos(0) = m_domainsize_prm[0] * 0.5;
                break;
        }
        collided = true;
    }
    // Y
    if(m_domainnegy_prm && inDomainPos(1) < -(m_domainsize_prm[1] * 0.5))
    {
        //cout << "Y col" << endl;
        colN = UT_Vector3(0, 1, 0) * m_domainOnlyRotXform;
        switch (m_domainbehaviour_prm)
        {
            case PASSTHROUGH:
                properties.colN = colN;
                return true;
                break;
            case KILL:
                properties.colN = colN;
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                return true;
                break;
            case BOUNCE:
                // update vel and pos
                solveCollisionVel(properties.vel, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_goalvel_prm, m_domainroughness_prm);
                inDomainPos(1) = -(m_domainsize_prm[1] * 0.5);
                break;
            case STICK:
                // update pos, stop particle
                inDomainPos(1) = -(m_domainsize_prm[1] * 0.5);
                break;
        }
        collided = true;
    }
    if(m_domainy_prm && inDomainPos(1) > (m_domainsize_prm[1] * 0.5))
    {
        //cout << "-Y col" << endl;
        colN = UT_Vector3(0, -1, 0) * m_domainOnlyRotXform;
        switch (m_domainbehaviour_prm)
        {
            case PASSTHROUGH:
                properties.colN = colN;
                return true;
                break;
            case KILL:
                properties.colN = colN;
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                return true;
                break;
            case BOUNCE:
                // update vel and pos
                solveCollisionVel(properties.vel, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_goalvel_prm, m_domainroughness_prm);
                inDomainPos(1) = m_domainsize_prm[1] * 0.5;
                break;
            case STICK:
                // update pos, stop particle
                inDomainPos(1) = m_domainsize_prm[1] * 0.5;
                break;
        }
        collided = true;
    }
    // Z
    if(m_domainnegz_prm && inDomainPos(2) < -(m_domainsize_prm[2] * 0.5))
    {
        //cout << "Z col" << endl;
        colN = UT_Vector3(0, 0, 1) * m_domainOnlyRotXform;
        switch (m_domainbehaviour_prm)
        {
            case PASSTHROUGH:
                properties.colN = colN;
                return true;
                break;
            case KILL:
                properties.colN = colN;
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                return true;
                break;
            case BOUNCE:
                // update vel and pos
                solveCollisionVel(properties.vel, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_goalvel_prm, m_domainroughness_prm);
                inDomainPos(2) = -(m_domainsize_prm[2] * 0.5);
                break;
            case STICK:
                // update pos, stop particle
                inDomainPos(2) = -(m_domainsize_prm[2] * 0.5);
                break;
        }
        collided = true;
    }
    if(m_domainz_prm && inDomainPos(2) > (m_domainsize_prm[2] * 0.5))
    {
        //cout << "-Z col" << endl;
        colN = UT_Vector3(0, 0, -1) * m_domainOnlyRotXform;
        switch (m_domainbehaviour_prm)
        {
            case PASSTHROUGH:
                properties.colN = colN;
                return true;
                break;
            case KILL:
                properties.colN = colN;
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                return true;
                break;
            case BOUNCE:
                // update vel and pos
                solveCollisionVel(properties.vel, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_goalvel_prm, m_domainroughness_prm);
                inDomainPos(2) = m_domainsize_prm[2] * 0.5;
                break;
            case STICK:
                // update pos, stop particle
                inDomainPos(2) = m_domainsize_prm[2] * 0.5;
                break;
        }
        collided = true;
    }

    if (collided)
    {
        switch (m_domainbehaviour_prm)
        {
            case BOUNCE:
                properties.pos = inDomainPos * m_domainNoScaleXform;
                break;
            case STICK:
                properties.pos = inDomainPos * m_domainNoScaleXform;
                properties.vel.assign(0, 0, 0);
                properties.state |= STUCK;
                properties.state &= ~MOVING;
                break;
        }
        properties.colN = colN;
        return true;
    }
    else
        return false;


    // Just in case
    return false;
}

UT_Vector3 
SOP_Phenomenon::reflectVector (const UT_Vector3 &incident, const UT_Vector3 &normal)
{
    // TODO: look if it is possible to improve this using vector math, VMath.h
    UT_Vector3 nI(incident);
    nI.normalize();
    UT_Vector3 nN(normal);
    nN.normalize();
    return nI - (2 * nN * nI.dot(nN));
}

void 
SOP_Phenomenon::solveCollisionVel (UT_Vector3 &vel, const UT_Vector3 colN, const fpreal32 bounciness,
        const fpreal32 friction, const float goalvel, const float roughness)
{
    vel = vel.length() * reflectVector(vel, colN);
    if(vel.length() > goalvel)
    {
        // Do bounciness (normal) and friction (tangential)
        UT_Vector3 vN(colN * vel.dot(colN));
        if(roughness)
        {
            UT_Matrix3 roughRot(1);
            UT_Vector3 axis(colN);
            // TODO: optimize roughness, do I need the extra axis vectors, or I
            // can const_cast colN, lets see if the axis vector is modified
            float randRot = TO_RAD(SYSfit(SYSfastRandom(m_seed), 0, 1, -roughness, roughness));
            cout << "Random rot: " << randRot << endl;
            roughRot.rotate(axis, TO_RAD(SYSfit(SYSfastRandom(m_seed), 0, 1, -roughness, roughness)));
            vel = (((vel - vN) * roughRot) * friction) + (vN * bounciness);
        }
        else
            vel = ((vel - vN) * friction) + (vN * bounciness);
    }
    //vel = (vel - vN)  + vN;
}
