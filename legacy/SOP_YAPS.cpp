/**
    * @file	    SOP_YAPS.cpp
    * @brief    Implement YAPS particle simulation tool
    *
    * @detail   YAPS is a tool to simulate particles.
    * The initial idea is to make a simple solver to make most common particle
    * simulations easier. Features: 
    * - Euler solver
    * - Collisions using volumes, metaballs or polygons
    * - Fields using metaballs or volumes
    * - CVEX to modify particle attributes at run time
    * - Multithreading
    * - Easier to use
    *
    * @author	    Pablo Gimenez <pablogipi@gmail.com>
    *
    * Created:	    July 04, 2014 - 11:04 AM
    *
    * Last Change: June 15, 2020 - 17:27 PM.
    *
 */

// HDK
#include <UT/UT_DSOVersion.h>
#include <string>
#include <cstdio>

#include <UT/UT_BoundingBox.h>
#include <UT/UT_Interrupt.h>
#include <UT/UT_Vector3.h>
#include <UT/UT_Vector4.h>
#include <UT/UT_Interrupt.h>
//#include <UT/UT_AutoInterrupt.h>
//#include <UT/UT_RandomSequence.h>
#include <UT/UT_StopWatch.h>
#include <UT/UT_Version.h>
#include <UT/UT_Ramp.h>
#include <UT/UT_Pixel.h>
#include <UT/UT_ThreadedAlgorithm.h>

#include <GA/GA_Stat.h>
#include <GA/GA_AttributeRefMap.h>
#include <GA/GA_AttributeFilter.h>
#include <GA/GA_AttributeDict.h>
#include <GA/GA_SplittableRange.h>

#include <GU/GU_Detail.h>
#include <GU/GU_PrimMesh.h>
#include <GU/GU_PrimPoly.h>
#include <GU/GU_PrimVolume.h>

#include <GEO/GEO_PrimPart.h>
#include <GA/GA_Iterator.h>
#include <UT/UT_WorkBuffer.h>
#include <OP/OP_NodeInfoParms.h>
//#include <GEO/GEO_AttributeOwner.h>

#include <GOP/GOP_Manager.h>

#include <PRM/PRM_Include.h>
#include <PRM/PRM_Parm.h>
#include <PRM/PRM_SpareData.h>
#include <PRM/PRM_Conditional.h>

#include <OP/OP_Director.h>
#include <OP/OP_CommandManager.h>       
#include <OP/OP_Operator.h>
#include <OP/OP_OperatorTable.h>
#include <OP/OP_Caller.h>

#include "SOP_YAPS.h"
#include "YAPS_Field.h"
#include "YAPS_Util.h"

#include "profile.h"

#include <iomanip>

using pgp::Profile;
using pgp::ProfileHDK;

//#define DEBUG 1

// Register new operator
void
newSopOperator(OP_OperatorTable *table)
{
    table->addOperator(new OP_Operator("yaps",
                "YAPS",
                SOP_YAPS::myConstructor,
                SOP_YAPS::myTemplateList,
                1,	// Min required sources
                3,	// Maximum sources
                0,  // No local vars
                OP_FLAG_GENERATOR)); // Set this as anode that generates new data
    const char *version =  "0.2.7";
    std::cout << std::endl << std::endl << "YAPS version: " << version << std::endl;
    std::cout << "Compiled on: " << BUILDSTAMP << std::endl;
}

// Version
const char  *SOP_YAPS::m_version      = "0.2.7";
const char  *SOP_YAPS::m_labelversion = "YAPS 0.2.7";

// Some colors
const UT_Color SOP_YAPS::m_R( UT_RGB, 0.9, 0, 0 );
const UT_Color SOP_YAPS::m_G( UT_RGB,0, 0.9, 0 );
const UT_Color SOP_YAPS::m_B( UT_RGB,0, 0, 0.9 );
const UT_Color SOP_YAPS::m_init_clr( UT_RGB,0, 0, 0.9 );
const UT_Color SOP_YAPS::m_sim_clr( UT_RGB,0.29, 0.565, 0.886 );
const UT_Color SOP_YAPS::m_reset_clr( UT_RGB,0.624, 0.329, 0.396 );

//
// Parameters names
//
// Top layer
PRM_Name 
SOP_YAPS::m_names[] = {
    PRM_Name("start",	    "Start Frame"),
    PRM_Name("version",	    SOP_YAPS::m_labelversion),
};

//PRM_Name SOP_YAPS::m_simSwitcher_names = "sim_switcher";
PRM_Name SOP_YAPS::m_simSwitcher_names("sim_switcher");

// Emitter tab
PRM_Name 
SOP_YAPS::m_emitters_names[] = {
    PRM_Name("emitters",         "Emitters"),
    PRM_Name("enableemitter_#",  "Enable Emitter"),
    PRM_Name("emituseinput_#",   "Use First Input"),
    PRM_Name("emitsoppath_#",    "Emitter SOP"),
    PRM_Name("emittype_#",       "Emission Type"),
    PRM_Name("birth_#",          "Birth Rate"),
    PRM_Name("emitrandom_#",     "Random Emission"),
    PRM_Name("emitattr_#",       "Emission Attribute"),
    PRM_Name("life_#",           "Life Expectancy"),
    PRM_Name("lifevar_#",        "Life Variance"),
    PRM_Name("inheritvel_#",     "Inherit Velocity"),
    PRM_Name("vel_#",            "Add Velocity"),
    PRM_Name("var_#",            "Variance"),
    PRM_Name("bounciness_#",     "Bounciness"),
    PRM_Name("friction_#",       "Friction"),
    PRM_Name("inheritattribs_#", "Inherit Attributes"),
    PRM_Name("inheritgroups_#",  "Inherit Groups"),
    PRM_Name("accurateemit_#",   "Accurate Emiter"),
};

// Colliders tab
PRM_Name 
SOP_YAPS::m_colliders_names[] = {
    PRM_Name("colliders",             "Colliders"),
    PRM_Name("enablecollider_#",      "Enable Collider"),
    PRM_Name("collideruseinput_#",    "Use Second Input"),
    PRM_Name("collidersoppath_#",     "Collider SOP"),
    PRM_Name("collisiontype_#",       "Collision Type"),
    PRM_Name("collisionbehaviour_#",  "Collision Behaviour"),
    PRM_Name("collisiongrp_#",        "Collision Group"),
    PRM_Name("collisionvelgrp_#",     "Velocity Volumes"),
    PRM_Name("collisionthreshold_#",  "Collision Threshold"),
    PRM_Name("collisionoffset_#",     "Collision Offset"),
    PRM_Name("collisionroughness_#",  "Roughness"),
    PRM_Name("collisionbounciness_#", "Bounciness"),
    PRM_Name("collisionfriction_#",   "Friction"),
    PRM_Name("scalecolvel_#",         "Collision Velocity"),
    PRM_Name("invertcollider_#",      "Invert"),
    PRM_Name("accuratecollider_#",    "Accurate Collider"),
};

// Fields tab
PRM_Name 
SOP_YAPS::m_fields_names[] = {
    PRM_Name("fields",            "Fields"),
    PRM_Name("enablefield_#",     "Enable Field"),
    PRM_Name("fielduseinput_#",   "Use Third Input"),
    PRM_Name("fieldsoppath_#",    "Field SOP"),
    PRM_Name("fieldtype_#",       "Field Type"),
    PRM_Name("fieldbehaviour_#",  "Field Behaviour"),
    PRM_Name("fieldgrp_#",        "Field Source Group"),
    PRM_Name("scalefield_#",      "Scale"),
    PRM_Name("fielddir_#",        "Add Directional"),
    PRM_Name("fieldadvecttype_#", "Advection Type"),
    PRM_Name("fieldapply_#",      "Apply Field To"),
    PRM_Name("fielddistscale_#",  "Distance Scale"),
    PRM_Name("fieldmaxdist_#",    "Max Scale Distance"),
    PRM_Name("fieldscaleramp_#",  "Distance Scale Ramp"),
    PRM_Name("invertfield_#",     "Invert"),
    PRM_Name("accuratefield_#",   "Accurate Field")
};

// Simulation tab
PRM_Name 
SOP_YAPS::m_simulation_names[] = {
    PRM_Name("gravity",          "Gravity"),
    PRM_Name( "simulationWorldColliders_switcher" ),
};
PRM_Name 
SOP_YAPS::m_simulation_ground_names[] = {
    PRM_Name("useground",        "Ground"),
    PRM_Name("groundheight",     "Ground Height"),
    PRM_Name("groundbehaviour",  "Collision Behaviour"),
    PRM_Name("groundroughness",  "Roughness"),
    PRM_Name("groundbounciness", "Bounciness"),
    PRM_Name("groundfriction",   "Friction"),
};
PRM_Name 
SOP_YAPS::m_simulation_terrain_names[] = {
    PRM_Name("useterrain",  "Terrain"),
    PRM_Name("terrainsoppath", "Terrain SOP"),
    PRM_Name("terrainbehaviour",  "Collision Behaviour"),
    PRM_Name("terrainroughness",  "Roughness"),
    PRM_Name("terrainbounciness", "Bounciness"),
    PRM_Name("terrainfriction",   "Friction"),
};
PRM_Name 
SOP_YAPS::m_simulation_domain_names[] = {
    PRM_Name("usedomain",        "Domain"),
    PRM_Name("domaincenter",     "Center"),
    PRM_Name("domainrotate",     "Rotate"),
    PRM_Name("domainsize",       "Size"),
    PRM_Name("domainx",          "+X"),
    PRM_Name("domainnegx",       "-X"),
    PRM_Name("domainy",          "+Y"),
    PRM_Name("domainnegy",       "-Y"),
    PRM_Name("domainz",          "+Z"),
    PRM_Name("domainnegz",       "-Z"),
    PRM_Name("domainbehaviour",  "Collision Behaviour"),
    PRM_Name("domainroughness",  "Roughness"),
    PRM_Name("domainbounciness", "Bounciness"),
    PRM_Name("domainfriction",   "Friction"),
};

// Solver tab
PRM_Name 
SOP_YAPS::m_solver_names[] = {
    PRM_Name("substeps",    "Substeps"),
    PRM_Name("seed",           "Seed"),
    PRM_Name("ignoremass",     "Ignore Mass"),
    PRM_Name("mass",           "Mass"),
    PRM_Name("ignoredrag",     "Ignore Drag"),
    PRM_Name("drag",           "Drag"),
    PRM_Name("goalvel",        "Goal Velocity"),
    PRM_Name("maxparticles",   "Max # of Particles"),
    PRM_Name("createpartprim", "Create Particle System Primitive"),
    PRM_Name("nomulti",        "Disable Multi Threading"),
    PRM_Name("debug",          "Debug"),
    PRM_Name("outputoutliner",          "Output Simulation Outliner"),
    PRM_Name("showoutliner",          "Show Simulation Outliner"),
    PRM_Name("outputprofile",          "Output Simulation Profile"),
    PRM_Name("cachesim",               "Cache Simulation"),
    PRM_Name("cachemaxframes",         "Max Cached Frames"),
    PRM_Name("cachemaxmem",            "Max Cache Memory (MB)"),
    PRM_Name("clearcache",             "Clear Cache"),
    PRM_Name("cachecomment",           "Show Cache in Node Comment"),
};

// Attributes tab
PRM_Name 
SOP_YAPS::m_attributes_names[] = {
    PRM_Name( "attributes_switcher" ),
    PRM_Name("stateattrs",            "State Attributes"),
    PRM_Name("collisionattrs",        "Collisions Attributes"),
    PRM_Name("collisionattrspersist", "SubFrames Persistant Collisions Attributes"),
    PRM_Name("speed",                 "Speed"),
    PRM_Name("justborngrp",           "Just Born Group"),
    PRM_Name("emittersgrp",           "Emitters Groups"),
    PRM_Name("emittersgrpprefix",     "Emitters Groups Prefix"),
};

// CVEX tab
/*
 *PRM_Name 
 *SOP_YAPS::m_cvex_names[] = {
 *};
 */
 

// Visualization tab
PRM_Name 
SOP_YAPS::m_visualization_names[] = {
    PRM_Name("enableguides",       "Enable Guides"),
    PRM_Name("groundsize",         "Ground Size"),
    PRM_Name("grounddiv",          "Ground Divisions"),
    PRM_Name("domaindiv",          "Domain Divisions"),
    PRM_Name("enableprevclr",      "Preview Color"),
    PRM_Name("prevclrattr",        "Preview Attribute"),
    PRM_Name("prevclrcustomattr",  "Custom Attribute"),
    PRM_Name("prevclrattrremap",   "Remap Min/Max Attribute"),
    PRM_Name("prevclrramppresets", "Ramp Presets"),
    PRM_Name("prevclrramp",        "Preview Color Ramp"),
};

//
// Parameters default
//
/// Default for vector at origin
PRM_Default 
SOP_YAPS::m_zeroVectorDefaults[3] = {
    PRM_Default(0, ""), 
    PRM_Default(0, ""), 
    PRM_Default(0, ""),
};

/// Default for vector at {1, 1, 1}
PRM_Default 
SOP_YAPS::m_oneVectorDefaults[3] = {
    PRM_Default(1, ""), 
    PRM_Default(1, ""), 
    PRM_Default(1, ""),
};

PRM_Default 
SOP_YAPS::m_zeroPairDefaults[2] = {
    PRM_Default(0, ""), 
    PRM_Default(0, ""), 
};

PRM_Default 
SOP_YAPS::m_zeroOnePairDefaults[2] = {
    PRM_Default(0, ""), 
    PRM_Default(1, ""), 
};

// Top layer
PRM_Default 
SOP_YAPS::m_defaults[] = {
    PRM_Default(1, "$FSTART"), // Start frame
    //PRM_Default(1, SOP_YAPS::m_labelversion), // Version
    PRM_Default(1, ""), // Version
};

// Tabs
// Number of parms per tab / Name
PRM_Default 
SOP_YAPS::m_simSwitcherDefaults[] = {
    PRM_Default(1, "EMITTERS"), 
    PRM_Default(1, "COLLIDERS"), 
    PRM_Default(1, "FIELDS"), 
    PRM_Default(5, "SIMULATION"), 
    PRM_Default(1, "ATTRIBUTES"), 
    PRM_Default(20, "SOLVER"), 
    PRM_Default(10, "VISUALIZATION"), 
};

// Emitter tab
PRM_Default 
SOP_YAPS::m_emitters_defaults[] = {
    PRM_Default(0, ""), // Emitter attribute
    PRM_Default(0, "*"), // Inherit attributes
};

// Colliders tab
/*
 *PRM_Default 
 *SOP_YAPS::m_colliders_defaults[] = {
 *};
 */

// Fields tab
/*
 *PRM_Default 
 *SOP_YAPS::m_fields_defaults[] = {
 *};
 */

// Simulation tab
PRM_Default 
SOP_YAPS::m_simulation_defaults[] = {
    PRM_Default(0, ""), PRM_Default(-9.8, ""), PRM_Default(0, ""), // Gravity
    PRM_Default(0.9, ""), // Bounciness
};

PRM_Default 
SOP_YAPS::m_simulationWorldCollidersSwitcherDefaults[] = {
    PRM_Default(5, "Ground"), 
    PRM_Default(5, "Terrain"), 
    PRM_Default(13, "Domain"), 
};

// Solver tab
/*
 *PRM_Default 
 *SOP_YAPS::m_solver_defaults[] = {
 *};
 */

// Attributes tab
PRM_Default 
SOP_YAPS::m_attributes_defaults[] = {
    PRM_Default(0, "emitter_"), // Inherit attributes
};

PRM_Default 
SOP_YAPS::m_attributesSwitcherDefaults[] = {
    PRM_Default(4, "Attributes"), 
    PRM_Default(3, "Groups"), 
    PRM_Default(0, "CVEX"), 
};

// CVEX tab
/*
 *PRM_Default 
 *SOP_YAPS::m_cvex_defaults[] = {
 *};
 */

// Visualization tab
PRM_Default 
SOP_YAPS::m_visualization_defaults[] = {
    PRM_Default(0, ""), // Preview attribute
    PRM_Default(0, ""), // Remap min
    PRM_Default(10, ""), // Remap max
};

//
// Parameters ranges
//
PRM_Range
SOP_YAPS::m_110R_range = PRM_Range(PRM_RANGE_RESTRICTED, 1, PRM_RANGE_UI, 10);
PRM_Range
SOP_YAPS::m_02R_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 2);
PRM_Range
SOP_YAPS::m_substeps_range = PRM_Range(PRM_RANGE_RESTRICTED, 1, PRM_RANGE_UI, 10);
PRM_Range
SOP_YAPS::m_life_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 10);
PRM_Range
SOP_YAPS::m_lifevar_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 1);
PRM_Range
SOP_YAPS::m_maxparticles_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 1000000);

//
// Parameters menus
//
// emit type
PRM_Item
SOP_YAPS::m_emittype_menu_items[] = {
    PRM_Item("0",   "From Points"),
    PRM_Item("1",   "All Points"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_emittype_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_emittype_menu_items);

// collision type
PRM_Item
SOP_YAPS::m_collisiontype_menu_items[] = {
    PRM_Item("0",   "Autodetect"),
    PRM_Item("1",   "Volume"),
    PRM_Item("2",   "Surface"),
    PRM_Item("3",   "Metaballs"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_collisiontype_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_collisiontype_menu_items);

// debug

PRM_Item
SOP_YAPS::m_debug_menu_items[] = {
    PRM_Item("0",   "No Debug Info"),
    PRM_Item("1",   "Basic Simulation Info"),
    PRM_Item("2",   "Advanced Info"),
    PRM_Item("3",   "Debug"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_debug_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_debug_menu_items);

// Collisions behaviour
PRM_Item
SOP_YAPS::m_collisionbehaviour_menu_items[] = {
    PRM_Item("0",   "No Collisions"),
    PRM_Item("1",   "Pass Through "),
    PRM_Item("2",   "Kill On Colision "),
    PRM_Item("3",   "Bounce "),
    PRM_Item("4",   "Stick "),
    //PRM_Item("5",   "Split (Not Implemented)"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_collisionbehaviour_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_collisionbehaviour_menu_items);

// Field type
PRM_Item
SOP_YAPS::m_fieldtype_menu_items[] = {
    PRM_Item("0",   "Autodetect"),
    PRM_Item("1",   "Volume"),
    PRM_Item("2",   "Surface"),
    PRM_Item("3",   "Metaballs"),
    PRM_Item("4",   "Points Cloud"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_fieldtype_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_fieldtype_menu_items);

// Field behaviour
PRM_Item
SOP_YAPS::m_fieldbehaviour_menu_items[] = {
    PRM_Item("0",   "Autodetect"),
    PRM_Item("1",   "Force"),
    PRM_Item("2",   "Advect"),
    PRM_Item("3",   "Drag"),
    PRM_Item("4",   "Kill"),
    PRM_Item("5",   "Density"),
    PRM_Item("6",   "Target ( TODO )"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_fieldbehaviour_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_fieldbehaviour_menu_items);

// Field apply to
PRM_Item
SOP_YAPS::m_fieldapply_menu_items[] = {
    PRM_Item("0",   "Affect Only Inside"),
    PRM_Item("1",   "Affect Only Outside"),
    PRM_Item("2",   "Affect Always "),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_fieldapply_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_fieldapply_menu_items);

// Field advect type
PRM_Item
SOP_YAPS::m_fieldadvecttype_menu_items[] = {
    PRM_Item("0",   "Affect Forces"),
    PRM_Item("1",   "Affect Velocity"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_fieldadvecttype_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_fieldadvecttype_menu_items);

// Preview color attr
PRM_Item
SOP_YAPS::m_prevclrattr_menu_items[] = {
    PRM_Item("0",   "Speed"),
    PRM_Item("1",   "Age"),
    PRM_Item("2",   "Age Normalized"),
    PRM_Item("3",   "Velocity"),
    PRM_Item("4",   "Acceleration"),
    PRM_Item("5",   "Collision"),
    PRM_Item("6",   "Custom"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_prevclrattr_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_prevclrattr_menu_items);

// Preview color attr
PRM_Item
SOP_YAPS::m_prevclrramppresets_menu_items[] = {
    PRM_Item("0",   "Blue To White"),
    PRM_Item("1",   "Infra-Red"),
    PRM_Item("2",   "White To Red"),
    PRM_Item("3",   "Grayscale"),
    PRM_Item("4",   "Black Body"),
    PRM_Item("5",   "Two Tone"),
    PRM_Item(0),
};
PRM_ChoiceList
SOP_YAPS::m_prevclrramppresets_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), m_prevclrramppresets_menu_items);

// Point attributes list
/*
 *static void
 *buildPointAttribMenu(void *data, PRM_Name *entries, int size,
 *        const PRM_SpareData *spare, const PRM_Parm *parm) 
 *{
 *    SOP_YAPS *sop = (SOP_YAPS *)data;
 *    const int         input = 0; // input from which to obtain attribs
 *    std::cout << "Entries: " << size << std::endl;
 *    std::cout << "Test token: " << entries[2].getLabel() << std::endl;
 *    std::cout << "Test token: " << entries[100].getLabel() << std::endl;
 *
 *    if (sop) {
 *        sop->fillAttribNameMenu( entries, size, GEO_POINT_DICT, input,
 *                SOP_Node::approveUserAttribsOnlyCB );
 *    std::cout << "Entries2: " << size << std::endl;
 *    }
 *}
 */

// Point float/int attributes list
/*
 *static void
 *buildPointFloatIntAttribMenu(void *data, PRM_Name *entries, int size,
 *        const PRM_SpareData *, const PRM_Parm *) 
 *{
 *    SOP_YAPS *sop = (SOP_YAPS *)data;
 *    const int         input = 0; // input from which to obtain attribs
 *
 *    if (sop) {
 *        sop->fillAttribNameMenu( entries, size, GEO_POINT_DICT, input,
 *                SOP_YAPS::approveUserFloatIntAttribsOnlyCB);
 *
 *    }
 *}
 */


/// Pretty printing attributes names
static UT_String
beautyAttributeName(const UT_String name)
{
    if(!strcmp(name.buffer(), "P"))
        return UT_String("Position  P");
    else if(!strcmp(name.buffer(), "N"))
        return UT_String("Normal  N");
    else if(!strcmp(name.buffer(), "v"))
        return UT_String("Velocity  v");
    else if(!strcmp(name.buffer(), "Cd"))
        return UT_String("Color  Cd");
    else if(!strcmp(name.buffer(), "force"))
        return UT_String("Force  force");
    else if(!strcmp(name.buffer(), "mass"))
        return UT_String("Mass  mass");
    else if(!strcmp(name.buffer(), "id"))
        return UT_String("Id  id");
    else if(!strcmp(name.buffer(), "class"))
        return UT_String("Partition  class");
    else if(!strcmp(name.buffer(), "age"))
        return UT_String("Particle age");
    else if(!strcmp(name.buffer(), "life"))
        return UT_String("Particle life span");
    else if(!strcmp(name.buffer(), "pstate"))
        return UT_String("Particle state");
    else
        return name;

}

/// Set sentinel entry to mark end of menu
static void
closeMenu( PRM_Name *entries, const int i=0 )
{

    entries[i].setToken("");
    entries[i].setLabel("");
}

/// Float or int scalar or vector attributes menu
static void
buildPointFloatIntScalarVectorAttribMenu(void *data, PRM_Name *entries, int size,
        const PRM_SpareData *, const PRM_Parm *) 
{
    SOP_YAPS *sop = (SOP_YAPS *)data;
    if(!sop)
    {
        closeMenu( entries );
        return;
    }

    OP_Context context (CHgetEvalTime());
    const GU_Detail *gdp = sop->getCookedGeo( context );
    const GA_AttributeDict *dict = &(gdp->pointAttribs());
    if(!dict)
    {
        closeMenu( entries );
        return;
    }
    const GA_Attribute *atr;
    UT_String name;
    int i = 0;
    if(dict->entries() > size)
    {
        closeMenu( entries );
        return;
    }

    for (GA_AttributeDict::iterator it = dict->begin(GA_SCOPE_PUBLIC);
            !it.atEnd(); ++it)
    {
        atr = it.attrib();
        name = atr->getName();
        if(SOP_YAPS::approveUserFloatIntScalarVectorAttribsOnlyCB(atr, data))
        {
            entries[i].setToken(name.buffer());
            entries[i].setLabel(beautyAttributeName(name).buffer());
            i++;
        }
    }
    closeMenu( entries, i );
}
/// Emitters menu for point attributes
static void
buildEmitterPointAttribMenu(void *data, PRM_Name *entries, int size,
        const PRM_SpareData *spare, const PRM_Parm *parm) 
{
    SOP_YAPS *sop = (SOP_YAPS *)data;
    if(!sop)
    {
        closeMenu( entries );
        return;
    }

    UT_StringArray tokens;
    UT_String parm_token(parm->getToken());
    parm_token.tokenize(tokens, "_");
    int parm_index = tokens(1).toInt();
    int useinput = sop->evalIntInst("emituseinput_#", &parm_index, 0, 0);
    UT_String soppath;
    sop->evalStringInst("emitsoppath_#", &parm_index, soppath, 0, 0);
    const GU_Detail *sourcegdp;
    //OP_Context(OPgetDirector()->getChannelManager()->CHgetEvalTime());
    OP_Context context (CHgetEvalTime());
    if(useinput)
        sourcegdp = sop->getInputLastGeo(0, context.getTime());
    else
    {
        SOP_Node *sopnode = sop->getSOPNode(soppath.buffer(), 0);
        if(sopnode)
        {
            sourcegdp = sopnode->getCookedGeo(context);
        }
        else
            return;
    }
    if (!sourcegdp)
    {
        closeMenu( entries );
        return;
    }

    bool(*approve)(const GA_Attribute *, void *) = 0;
    if(!strcmp(tokens(0).buffer(), "emitattr"))
        approve = SOP_YAPS::approveUserFloatIntAttribsOnlyCB;
    //else
        //approve = SOP_Node::approveUserAttribsOnlyCB;

    const GA_AttributeDict *dict = &(sourcegdp->pointAttribs());
    const GA_Attribute *atr;
    UT_String name;
    int i = 0;
    if(dict->entries() > size)
    {
        closeMenu( entries );
        return;
    }
    //entries = new PRM_Name[dict->entries() + 1];
    for (GA_AttributeDict::iterator it = dict->begin(GA_SCOPE_PUBLIC);
            !it.atEnd(); ++it)
    {
        atr = it.attrib();
        name = atr->getName();
        if(!approve || approve(atr, data))
        {
            entries[i].setToken(name.buffer());
            //entries[i].setLabel(name.buffer());
            entries[i].setLabel(beautyAttributeName(name).buffer());
            i++;
        }
    }
    closeMenu( entries, i );
}

static void
buildEmitterPointGroupsMenu(void *data, PRM_Name *entries, int size,
        const PRM_SpareData *spare, const PRM_Parm *parm) 
{
    SOP_YAPS *sop = (SOP_YAPS *)data;
    if(!sop)
    {
        closeMenu( entries );
        return;
    }

    UT_StringArray tokens;
    UT_String parm_token(parm->getToken());
    parm_token.tokenize(tokens, "_");
    int parm_index = tokens(1).toInt();
    int useinput = sop->evalIntInst("emituseinput_#", &parm_index, 0, 0);
    UT_String soppath;
    sop->evalStringInst("emitsoppath_#", &parm_index, soppath, 0, 0);
    const GU_Detail *sourcegdp;
    //OP_Context(OPgetDirector()->getChannelManager()->CHgetEvalTime());
    OP_Context context (CHgetEvalTime());
    if(useinput)
        sourcegdp = sop->getInputLastGeo(0, context.getTime());
    else
    {
        SOP_Node *sopnode = sop->getSOPNode(soppath.buffer(), 0);
        if(sopnode)
        {
            sourcegdp = sopnode->getCookedGeo(context);
        }
        else
            return;
    }
    if (!sourcegdp)
    {
        closeMenu( entries );
        return;
    }
    GA_PointGroup *ptgrp;
    int i = 0;
    UT_String name;
    GA_FOR_ALL_POINTGROUPS	(sourcegdp, ptgrp)
    {
        if(ptgrp->isDetached() || ptgrp->getInternal() )
            continue;
        name = ptgrp->getName();
        entries[i].setToken(name.buffer());
        entries[i].setLabel(name.buffer());
        i++;
    }
    closeMenu( entries, i );
}

static void
buildFieldPrimsGroupsMenu(void *data, PRM_Name *entries, int size,
        const PRM_SpareData *spare, const PRM_Parm *parm) 
{
    SOP_YAPS *sop = (SOP_YAPS *)data;
    if(!sop)
    {
        closeMenu( entries );
        return;
    }

    const GU_Detail *field_gdp;
    SOP_Node *field_sopnode;
    UT_StringArray tokens;
    UT_String parm_token(parm->getToken());
    parm_token.tokenize(tokens, "_");
    int parm_index = tokens(1).toInt();
    if( tokens(0) == "collisiongrp" || tokens(0) == "collisionvelgrp")
    {
        // Collision field
        if( !sop->getNColliders() )
        {
            closeMenu( entries );
            return;
        }
        const Field *collider = sop->getCollider( parm_index - 1 );
        if( collider )
        {
            field_sopnode = collider->getSOPNode();
            field_gdp = collider->getDetail();
        }
    }
    else if( tokens(0) == "fieldgrp" )
    {
        // Generic field
        if( !sop->getNFields() )
        {
            closeMenu( entries );
            return;
        }
        const Field *field = sop->getField( parm_index - 1 );
        if( field )
        {
            field_sopnode = field->getSOPNode();
            field_gdp = field->getDetail();
        }
    }
    else
    {
        closeMenu( entries );
        return;
    }

    if( !field_sopnode || !field_gdp )
    {
        closeMenu( entries );
        return;
    }

    // Get prim groups:
    GA_PrimitiveGroup *primgrp;
    int i = 0;
    UT_String name;
    GA_FOR_ALL_PRIMGROUPS( field_gdp, primgrp )
    {
        if( primgrp->isDetached() || primgrp->getInternal() )
            continue;
        name = primgrp->getName();
        entries[i].setToken( name.buffer() );
        entries[i].setLabel( name.buffer() );
        i++;
    }
    // Get prim names
    GA_ROHandleS name_hndl( field_gdp->findPrimitiveAttribute("name") );
    UT_StringArray vectornames;
    UT_String token;
    if( name_hndl.isValid() )
    {
        entries[i].setTokenAndLabel(PRM_Name::mySeparator, PRM_Name::mySeparator);
        i++;
        const GA_AIFSharedStringTuple *nameAIF = 
            name_hndl.getAttribute()->getAIFSharedStringTuple();
        for( GA_AIFSharedStringTuple::iterator it = nameAIF->begin(name_hndl.getAttribute()); 
                !it.atEnd(); it++ )
        {
            token = it.getString();
            name = "@name=";
            name += token;
            entries[i].setToken( name.buffer() );
            name = "@";
            name += token;
            entries[i].setLabel( name.buffer() );
            if( token.countChar( '.' ) )
            {
                //std::cout << "Found vector volume" << std::endl;
                token.eraseTail( 2 );
                vectornames.append( token.buffer() );
            }
            i++;
        }
    }
    // Add vector volumes entries
    if( vectornames.entries( ) )
    {
        entries[i].setTokenAndLabel(PRM_Name::mySeparator, PRM_Name::mySeparator);
        i++;
        vectornames.sort();
        vectornames.sortedRemoveDuplicates();
        for( int a = 0; a < vectornames.entries( ); a++ )
        {
            token = vectornames(a);
            name = "@name=";
            name += token;
            name += ".*";
            entries[i].setToken( name.buffer() );
            name = "@";
            name += token;
            name += ".*";
            entries[i].setLabel( name.buffer() );
            i++;
        }
    }

    closeMenu( entries, i );

    //sop->buildGroupsFromSop(field_sopnode, parm, spare, GA_ATTRIB_PRIMITIVE, 0, entries, size);
    //sop->buildNamedPrims(1, entries, size, parm, true, true );

}

PRM_ChoiceList    
SOP_YAPS::m_emitterattrib_menu ((PRM_ChoiceListType)(PRM_CHOICELIST_REPLACE),
        buildEmitterPointAttribMenu);

PRM_ChoiceList    
SOP_YAPS::m_emitterpointattribs_menu ((PRM_ChoiceListType)(PRM_CHOICELIST_TOGGLE),
        buildEmitterPointAttribMenu);
    
PRM_ChoiceList    
SOP_YAPS::m_emitterpointgroups_menu ((PRM_ChoiceListType)(PRM_CHOICELIST_TOGGLE),
        buildEmitterPointGroupsMenu);

PRM_ChoiceList    
SOP_YAPS::m_prevclrcustomattr_menu ((PRM_ChoiceListType)(PRM_CHOICELIST_REPLACE),
        buildPointFloatIntScalarVectorAttribMenu);

PRM_ChoiceList
SOP_YAPS::m_fieldgrp_menu ((PRM_ChoiceListType)(PRM_CHOICELIST_REPLACE),
        buildFieldPrimsGroupsMenu);
PRM_ChoiceList
SOP_YAPS::m_fieldvelgrp_menu ((PRM_ChoiceListType)(PRM_CHOICELIST_TOGGLE),
        buildFieldPrimsGroupsMenu);

//
// Parameters help
//
// Top layer
const char  *SOP_YAPS::m_start_help                 = "Set simulation start frame. Sim will be rest at this frame";

// Emitters tab
    const char  *SOP_YAPS::m_enableemitter_help         = "Enable particle emission from this emitter";
    const char  *SOP_YAPS::m_emituseinput_help          = "Use first input as source for this emitter";
    const char  *SOP_YAPS::m_emitsoppath_help           = "Use this SOP geometry as source";
    const char  *SOP_YAPS::m_emittype_help              = "Emission type. All point emission types";
    const char  *SOP_YAPS::m_emitrandom_help            = "Enable random point emission. Shuffles source points order when emitting";
    const char  *SOP_YAPS::m_birth_help                 = "Birth rate. Number of particles to create per simulation step";
    const char  *SOP_YAPS::m_emitattr_help              = "Attribute used to control probability of emission. Float and integer attributes allowed. Probability will be measured between [0, 1]";
    const char  *SOP_YAPS::m_life_help                  = "How long the particle will live (in seconds)";
    const char  *SOP_YAPS::m_lifevar_help               = "Particles will live the number of seconds in Life expectancy, plus or minus this number of seconds. Use 0 for no variance.";
    const char  *SOP_YAPS::m_inheritvel_help            = "Scale amount of velocity to inherit from source point";
    const char  *SOP_YAPS::m_vel_help                   = "Add to inherit velocity.";
    const char  *SOP_YAPS::m_var_help                   = "Add variance to inherit velocity. The node will add +/- from 0 to this number along each axis";
    const char  *SOP_YAPS::m_bounciness_help                   = "Particles collision bounciness";
    const char  *SOP_YAPS::m_friction_help                   = "Particles collisions friction";
    const char  *SOP_YAPS::m_inheritattribs_help        = "Attributes to be inherited by emitted particles";
    const char  *SOP_YAPS::m_inheritgroups_help         = "Groups to be inherited by emitted particles";
    const char  *SOP_YAPS::m_accurateemit_help          = "Sample emitter geometry at subsamples. More accurate emission, useful for fast moving emission points.";

// Colliders tab
    const char  *SOP_YAPS::m_enablecollider_help      = "Enable particle collisions with this geometry";
    const char  *SOP_YAPS::m_collideruseinput_help    = "Collision geo use second input from the node";
    const char  *SOP_YAPS::m_collidersoppath_help     = "Collision geo SOP path, in case it is not using second input.";
    const char  *SOP_YAPS::m_collisiontype_help       = "Collision type. Depending on the nature of the collision geometry, different methods are used.";
    const char  *SOP_YAPS::m_collisionbehaviour_help  = "Collision behaviour, how to react to collisions";
    const char  *SOP_YAPS::m_collisiongrp_help        = "Use a group of primitives rather than the whole geometry.";
    const char  *SOP_YAPS::m_collisionvelgrp_help     = "What volumes use for collision velocity";
    const char  *SOP_YAPS::m_collisionthreshold_help  = "Particles inside this range to the collision surface may collide before actually hitting the surface. Useful to simulated kind of roughness in the collision surface. For density colliders, fog and metaballs, this will scale collision probability";
    const char  *SOP_YAPS::m_collisionoffset_help     = "Offset from the collision surface.";
    const char  *SOP_YAPS::m_collisionroughness_help  = "Simulates small imperfections on collision surface. Adding randomness to bounces directions. This values is a variance in degrees.";
    const char  *SOP_YAPS::m_collisionbounciness_help = "Amount of energy accumulated after collision";
    const char  *SOP_YAPS::m_collisionfriction_help   = "Friction between particles and collision surface. This is a force against the particle motion and the collision normal";
    const char  *SOP_YAPS::m_scalecolvel_help         = "Scale collision object velocity";
    const char  *SOP_YAPS::m_invertcollider_help      = "Invert collision field values. For SDF invert sign, for density or metaball fields use the complement of the density value,";
    const char  *SOP_YAPS::m_accuratecollider_help    = "Sample collision geometry at subsamples. More accurate collision, useful for fast moving collision objects. Only polygons can be interpolated correctly.";

// Fields tab
    const char  *SOP_YAPS::m_enablefield_help      = "Use this field in the simulation";
    const char  *SOP_YAPS::m_fielduseinput_help    = "Field geo use third input from the node";
    const char  *SOP_YAPS::m_fieldsoppath_help     = "field geo SOP path, in case it is not using third input.";
    const char  *SOP_YAPS::m_fieldtype_help       = "Field type. Depending on the nature of the field geometry, different methods are used.";
    const char  *SOP_YAPS::m_fieldbehaviour_help  = "Field behaviour, how this field affects the simulation";
    const char  *SOP_YAPS::m_fieldgrp_help        = "Use a group of primitives rather than the whole geometry.";
    const char  *SOP_YAPS::m_scalefield_help        = "Scale field effect";
    const char  *SOP_YAPS::m_fielddir_help        = "Field directional effect, add force or velocity";
    const char  *SOP_YAPS::m_fieldapply_help        = "When field gemetry defines a closed surface, whether or not fiels is apply inside, outside or alway";
    const char  *SOP_YAPS::m_fielddistscale_help        = "If field geo defines a closed surface, whether or not apply a scale based on distance";
    const char  *SOP_YAPS::m_fieldmaxdist_help        = "If field geo defines a closed surface, maximum distance when using scale by distance";
    const char  *SOP_YAPS::m_fieldscaleramp_help        = "If field geo defines a closed surface, remap scale based on distance";
    const char  *SOP_YAPS::m_fieldadvecttype_help        = "Choose type of advection, affect force or velocity.";
    const char  *SOP_YAPS::m_invertfield_help        = "Invert field effect";
    const char  *SOP_YAPS::m_accuratefield_help        = "Invert field effect";

// Simulation tab
    const char  *SOP_YAPS::m_gravity_help               = "Simulation world gravity acceleration";
    const char  *SOP_YAPS::m_useground_help             = "Enable generic ground collider";
    const char  *SOP_YAPS::m_groundheight_help          = "Ground height";
    const char  *SOP_YAPS::m_groundbehaviour_help       = "Ground collision behaviour";
    const char  *SOP_YAPS::m_groundroughness_help       = "Simulates small imperfections in ground surface. Adding randomness to bounces directions. This values is a variance in degrees.";
    const char  *SOP_YAPS::m_groundbounciness_help      = "Amount of energy accumulated after collision with ground";
    const char  *SOP_YAPS::m_groundfriction_help        = "Friction between particles and the ground. This is a force against the particle motion and the collision normal";
    const char  *SOP_YAPS::m_useterrain_help            = "Enable terrain heighfield collider";
    const char  *SOP_YAPS::m_terrainsoppath_help            = "Path to SOP with the terrain heighfield geometry";
    const char  *SOP_YAPS::m_terrainbehaviour_help       = "Terrain collision behaviour";
    const char  *SOP_YAPS::m_terrainroughness_help       = "Simulates small imperfections in terrain surface. Adding randomness to bounces directions. This values is a variance in degrees.";
    const char  *SOP_YAPS::m_terrainbounciness_help      = "Amount of energy accumulated after collision with terrain";
    const char  *SOP_YAPS::m_terrainfriction_help        = "Friction between particles and the terrain. This is a force against the particle motion and the collision normal";
    const char  *SOP_YAPS::m_usedomain_help             = "Enable world domain";
    const char  *SOP_YAPS::m_domaincenter_help          = "Simulation domain center";
    const char  *SOP_YAPS::m_domainrotate_help          = "Simulation domain rotation";
    const char  *SOP_YAPS::m_domainsize_help            = "Simulation domain dimensions";
    const char  *SOP_YAPS::m_domainx_help               = "Close, calculate collisions with simulation domain X axis";
    const char  *SOP_YAPS::m_domainnegx_help            = "Close, calculate collisions with simulation domain -X axis";
    const char  *SOP_YAPS::m_domainy_help               = "Close, calculate collisions with simulation domain Y axis";
    const char  *SOP_YAPS::m_domainnegy_help            = "Close, calculate collisions with simulation domain -Y axis";
    const char  *SOP_YAPS::m_domainz_help               = "Close, calculate collisions with simulation domain Z axis";
    const char  *SOP_YAPS::m_domainnegz_help            = "Close, calculate collisions with simulation domain -Z axis";
    const char  *SOP_YAPS::m_domainbehaviour_help       = "Domain collisions behaviour";
    const char  *SOP_YAPS::m_domainroughness_help       = "Simulates small imperfections in ground surface. Adding randomness to bounces directions. This values is a variance in degrees.";
    const char  *SOP_YAPS::m_domainbounciness_help      = "Amount of energy accumulated after collision with domain";
    const char  *SOP_YAPS::m_domainfriction_help        = "Friction between particles and the domain. This is a force against the particle motion and the collision normal";

// Attributes tab
    const char  *SOP_YAPS::m_stateattrs_help            = "Create boolean attributes that represents different particle states. Explodes pstate bitmask";
    const char  *SOP_YAPS::m_collisionattrs_help        = "Attributes with information about collision suffered by the particle, see help to know more about what information is saved";
    const char  *SOP_YAPS::m_collisionattrspersist_help = "Make collisions detected at subframes persist till the end of the simulated frame";
    const char  *SOP_YAPS::m_speed_help                 = "Stores velocity length/amount";
    // Groups
        const char  *SOP_YAPS::m_justborngrp_help       = "Create a group called justBorn for just created particles";
        const char  *SOP_YAPS::m_emittersgrp_help       = "Create groups for every emitter";
        const char  *SOP_YAPS::m_emittersgrpprefix_help = "Prefix fro emitters groups names";
    // CVEX tab

// Solver tab
    const char  *SOP_YAPS::m_substeps_help              = "Simulation steps per frame. More than 1 will perform oversampling, more samples per frame";
    const char  *SOP_YAPS::m_seed_help                  = "Set seed for simulation. Change it to get variations for the same sim";
    const char  *SOP_YAPS::m_ignoremass_help            = "Dont use mass in dynamic calcualtions";
    const char  *SOP_YAPS::m_mass_help                  = "Global mass scale. If mass attribute doesn't exists then it will assume a base mass of 1 for every particle, and this value will be effectively the particle mass.";
    const char  *SOP_YAPS::m_ignoredrag_help            = "Don't add an implicit drag into dynamic calculations. This implicit drag simulates a kind of air resist to particlemotion.";
    const char  *SOP_YAPS::m_drag_help                  = "Global drag scale. If drag attribute doesn't exists then it will assume a base drag of 1 for every particle, and this value will be effectively the drag amount.";
    const char  *SOP_YAPS::m_goalvel_help               = "Bounciness and friction will affect velocities until it is smaller than this value";
    const char  *SOP_YAPS::m_maxparticles_help          = "Controls the maximum number of particles that can exist in the simulation at any given moment. A value of 0 means particles can always be birthed.";
    const char  *SOP_YAPS::m_createpartprim_help        = "By default the resulting geometry will be just points. If you want to put them into a particle system primitive just check this option.";
    const char  *SOP_YAPS::m_debug_help                 = "Output useful information to the console. Different levels of verbosity useful to debug simulations.";
    const char  *SOP_YAPS::m_nomulti_help               = "Disable multi threading. Useful for debugging";
    const char  *SOP_YAPS::m_outputoutliner_help        = "Output simulation outliner info to the terminal";
    const char  *SOP_YAPS::m_showoutliner_help          = "Show a window with simulation outliner info ";
    const char  *SOP_YAPS::m_outputprofile_help         = "Output simulation profile info to the terminal. It will DISABLE multi threading";

// Visualization tab
    const char  *SOP_YAPS::m_enableguides_help          = "Enable guides geometry, like particles bbox, ground, domain, colliders and fields, etc ...";
    const char  *SOP_YAPS::m_groundsize_help            = "Ground collider preview size";
    const char  *SOP_YAPS::m_grounddiv_help             = "Ground collider preview divisions";
    const char  *SOP_YAPS::m_domaindiv_help             = "Domain collider preview divisions";
    const char *SOP_YAPS::m_enableprevclr_help          = "Enable particle color pre visualization based on attributes";
    const char *SOP_YAPS::m_prevclrattr_help            = "Attribute to use for color guide";
    const char *SOP_YAPS::m_prevclrcustomattr_help      = "Custom attribute for previz";
    const char *SOP_YAPS::m_prevclrattrremap_help       = "Remap max/min values from attribute into ramp";
    const char *SOP_YAPS::m_prevclrramp_help            = "Color ramp indexed by preview attribute.";



//
// Parameters disable list
//
PRM_Conditional     SOP_YAPS::m_groundsize_disable("{ enableguides == 0 } { useground == 0 }");
PRM_Conditional     SOP_YAPS::m_grounddiv_disable ("{ enableguides == 0 } { useground == 0 }");
PRM_Conditional     SOP_YAPS::m_domaindiv_disable("{ enableguides == 0 } { usedomain == 0 }");
PRM_Conditional     SOP_YAPS::m_useground_disable("{ useground == 0 }");
PRM_Conditional     SOP_YAPS::m_usegroundbounce_disable("{ useground == 0 } { groundbehaviour != 3 }");
PRM_Conditional     SOP_YAPS::m_useterrain_disable("{ useterrain == 0 }");
PRM_Conditional     SOP_YAPS::m_usedomain_disable("{ usedomain == 0 }");
PRM_Conditional     SOP_YAPS::m_usedomainbounce_disable("{ usedomain == 0 } { domainbehaviour != 3 }");
PRM_Conditional     SOP_YAPS::m_mass_disable("{ ignoremass == 1 }");
PRM_Conditional     SOP_YAPS::m_drag_disable("{ ignoredrag == 1 }");
PRM_Conditional     SOP_YAPS::m_enableemit_disable("{ enableemitter_# == 0 }");
PRM_Conditional     SOP_YAPS::m_emitsoppath_disable("{ enableemitter_# == 0 } { emituseinput_# == 1 }");
PRM_Conditional     SOP_YAPS::m_emittypepoints_disable("{ enableemitter_# == 0 } { emittype_# != 0 }");
//PRM_Conditional     SOP_YAPS::m_emitrandom_disable("{ enableemitter_# == 0 } { emitrandom_# == 0 }");
PRM_Conditional     SOP_YAPS::m_emitrandom_disable("{ enableemitter_# == 0 }");
PRM_Conditional     SOP_YAPS::m_emittersgrpprefix_disable("{ emittersgrp == 0 }");
PRM_Conditional     SOP_YAPS::m_enableprevclr_disable("{ enableprevclr == 0 }");
PRM_Conditional     SOP_YAPS::m_prevclrcustomattr_disable("{ enableprevclr == 0 } { prevclrattr != 6 }");
PRM_Conditional     SOP_YAPS::m_prevclrremap_disable("{ enableprevclr == 0 } { prevclrattr == 3 } { prevclrattr == 2 }");
PRM_Conditional     SOP_YAPS::m_prevclrramp_disable("{ enableprevclr == 0 } { prevclrattr == 3 }");
PRM_Conditional     SOP_YAPS::m_enablecollider_disable("{ enablecollider_# == 0 }");
PRM_Conditional     SOP_YAPS::m_collidersoppath_disable("{ enablecollider_# == 0 } { collideruseinput_# == 1 }");
PRM_Conditional     SOP_YAPS::m_collisionbounce_disable("{ enablecollider_# == 0 } { collisionbehaviour_# != 3 }");
PRM_Conditional     SOP_YAPS::m_invertcollider_disable("{ enablecollider_# == 0 } { collisiontype_# > 2 }");
PRM_Conditional     SOP_YAPS::m_enablefield_disable("{ enablefield_# == 0 }");
PRM_Conditional     SOP_YAPS::m_fieldsoppath_disable("{ enablefield_# == 0 } { fielduseinput_# == 1 }");
PRM_Conditional     SOP_YAPS::m_invertfield_disable("{ enablefield_# == 0 } { fieldtype_# > 2 }");
PRM_Conditional     SOP_YAPS::m_fieldapply_disable("{ enablefield_# == 0 } { fieldtype_# == 2 }");
PRM_Conditional     SOP_YAPS::m_fieldmaxdist_disable("{ enablefield_# == 0 } { fielddistscale_# == 0 }");
PRM_Conditional     SOP_YAPS::m_fieldscaleramp_disable("{ enablefield_# == 0 } { fielddistscale_# == 0 }");
PRM_ConditionalSwitcher SOP_YAPS::m_simulationworldcollisionsswitch_disable(PRM_ConditionalSwitcherArgs()  
        << PRM_ConditionalSwitcherItem( 0, "{useground == 0}", PRM_ConditionalType::PRM_CONDTYPE_HIDE )
        << PRM_ConditionalSwitcherItem( 1, "{useterrain == 0}", PRM_ConditionalType::PRM_CONDTYPE_HIDE )
        << PRM_ConditionalSwitcherItem( 2, "{usedomain == 0}", PRM_ConditionalType::PRM_CONDTYPE_HIDE )
        );

//
// Parameters spare data
//
PRM_SpareData 
SOP_YAPS::previewColorRampSpare(PRM_SpareArgs()
        << PRM_SpareToken("rampshowcontrolsdefault", "0")
        << PRM_SpareToken("rampcolordefault", "1pos ( 0 ) "
            "1c ( 0 0 1 ) 1interp ( linear ) "
            "2pos ( 1 ) 2c ( 1 1 1 ) 2interp "
            "( linear )"));

PRM_SpareData 
SOP_YAPS::scaleFieldRampSpare(PRM_SpareArgs()
        << PRM_SpareToken("rampshowcontrolsdefault", "0")
        << PRM_SpareToken("rampfloatdefault", "1pos ( 0 ) 1value ( 1 ) 1interp ( linear ) "
            "2pos ( 1 ) 2value ( 0 ) 2interp ( linear )"));
//
// Parameters definitions
//

// Emitter
PRM_Template 
SOP_YAPS::m_emitter_parms[] = 
{
    PRM_Template(PRM_TOGGLE,      1, &m_emitters_names[1], PRMoneDefaults, 0, 0, 0, 0, 1, m_enableemitter_help, 0), // Enable emitter
    PRM_Template(PRM_TOGGLE_E,      1, &m_emitters_names[2], PRMoneDefaults, 0, 0, 0, 0, 1, m_emituseinput_help, &m_enableemit_disable), // Use first input for emission
    PRM_Template(PRM_STRING_OPREF, PRM_TYPE_DYNAMIC_PATH, 1, &m_emitters_names[3], PRMzeroDefaults, 0, 0, 0, &PRM_SpareData::sopPath, 1, m_emitsoppath_help, &m_emitsoppath_disable), // Emitter SOP
    PRM_Template(PRM_INT_E,      1, &m_emitters_names[4], PRMzeroDefaults, &m_emittype_menu, 0, 0, 0, 1, m_emittype_help, &m_enableemit_disable), // Emission type
    PRM_Template(PRM_INT,    1, &m_emitters_names[5],  PRMtenDefaults,  0, 0, 0, 0, 1, m_birth_help, &m_emittypepoints_disable), // Birth Rate
    //PRM_Template(PRM_TOGGLE_E,      1, &m_emitters_names[6], PRMzeroDefaults, 0, 0, 0, 0, 1, m_emitrandom_help, &m_emittypepoints_disable), // Random emission
    PRM_Template(PRM_TOGGLE_E,      1, &m_emitters_names[6], PRMzeroDefaults, 0, 0, 0, 0, 1, m_emitrandom_help, &m_enableemit_disable), // Random emission
    PRM_Template(PRM_STRING, 1, &m_emitters_names[7], &m_emitters_defaults[0], &m_emitterattrib_menu , 0, 0, 0, 1, m_emitattr_help, &m_emitrandom_disable), // Emitter attribute
    PRM_Template(PRM_FLT,    1, &m_emitters_names[8],  PRMtenDefaults, 0, &m_life_range, 0, 0, 1, m_life_help, &m_enableemit_disable), // Life
    PRM_Template(PRM_FLT,    1, &m_emitters_names[9],  PRMzeroDefaults, 0, &m_lifevar_range, 0, 0, 1, m_lifevar_help, &m_enableemit_disable), // Life variance
    PRM_Template(PRM_FLT,    1, &m_emitters_names[10], PRMoneDefaults, 0, 0, 0, 0, 1, m_inheritvel_help, &m_enableemit_disable), // Inherit Velocity
    PRM_Template(PRM_XYZ,    3, &m_emitters_names[11], m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_vel_help, &m_enableemit_disable), // Add Velocity
    PRM_Template(PRM_XYZ,    3, &m_emitters_names[12], m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_var_help, &m_enableemit_disable), // Variance
    PRM_Template(PRM_FLT,    1, &m_emitters_names[13],  &m_simulation_defaults[3], 0, &m_lifevar_range, 0, 0, 1, m_bounciness_help, &m_enableemit_disable), // Collision bounciness
    PRM_Template(PRM_FLT,    1, &m_emitters_names[14],  PRMpointOneDefaults, 0, &m_lifevar_range, 0, 0, 1, m_friction_help, &m_enableemit_disable), // Collision friction
    PRM_Template(PRM_STRING, 1, &m_emitters_names[15], &m_emitters_defaults[1], &m_emitterpointattribs_menu, 0, 0, 0, 1, m_inheritattribs_help, &m_enableemit_disable), // Inherit attributes
    PRM_Template(PRM_STRING, 1, &m_emitters_names[16], &m_emitters_defaults[1], &m_emitterpointgroups_menu, 0, 0, 0, 1, m_inheritgroups_help, &m_enableemit_disable), // Inherit groups
    PRM_Template(PRM_TOGGLE_E,      1, &m_emitters_names[17], PRMzeroDefaults, 0, 0, 0, 0, 1, m_accurateemit_help, &m_enableemit_disable), // Accurate emission

    PRM_Template()
};

// Collider
PRM_Template 
SOP_YAPS::m_collider_parms[] = 
{
    PRM_Template(PRM_TOGGLE, 1, &m_colliders_names[1], PRMoneDefaults, 0, 0, 0, 0, 1, m_enablecollider_help, 0), // Enable collider
    PRM_Template(PRM_TOGGLE_E, 1, &m_colliders_names[2], PRMoneDefaults, 0, 0, 0, 0, 1, m_collideruseinput_help, &m_enablecollider_disable), // Use second input for collision
    PRM_Template(PRM_STRING_OPREF, PRM_TYPE_DYNAMIC_PATH, 1, &m_colliders_names[3], PRMzeroDefaults, 0, 0, 0, &PRM_SpareData::sopPath, 1, m_collidersoppath_help, &m_collidersoppath_disable), // Collider SOP
    PRM_Template(PRM_INT_E, 1, &m_colliders_names[4], PRMzeroDefaults, &m_collisiontype_menu, 0, 0, 0, 1, m_collisiontype_help, &m_enablecollider_disable), // Collision type
    PRM_Template(PRM_ORD_E, 1, &m_colliders_names[5], PRMthreeDefaults, &m_collisionbehaviour_menu, 0, 0, 0, 1, m_collisionbehaviour_help, &m_enablecollider_disable), // Collision Behaviour
    PRM_Template(PRM_STRING, 1, &m_colliders_names[6], PRMzeroDefaults, &m_fieldgrp_menu , 0, 0, 0, 1, m_collisiongrp_help, &m_enablecollider_disable), // Collider Group
    PRM_Template(PRM_STRING, 1, &m_colliders_names[7], PRMzeroDefaults, &m_fieldvelgrp_menu , 0, 0, 0, 1, m_collisionvelgrp_help, &m_invertcollider_disable), // Velocity Volumes
    PRM_Template(PRM_FLT, 1, &m_colliders_names[8],  PRMzeroDefaults, 0, &PRMradiusRange, 0, 0, 1, m_collisionthreshold_help, &m_enablecollider_disable), // Collision threshold
    PRM_Template(PRM_FLT, 1, &m_colliders_names[9],  PRMzeroDefaults, 0, &PRMradiusRange, 0, 0, 1, m_collisionoffset_help, &m_enablecollider_disable), // Collision offset
    PRM_Template(PRM_FLT, 1, &m_colliders_names[10], PRMzeroDefaults, 0, &PRMrolloffRange, 0, 0, 1, m_collisionroughness_help, &m_collisionbounce_disable), // Collision Roughness
    PRM_Template(PRM_FLT, 1, &m_colliders_names[11], &m_simulation_defaults[3], 0, &PRMunitRange, 0, 0, 1, m_collisionbounciness_help, &m_collisionbounce_disable), // Collision Bounciness
    PRM_Template(PRM_FLT, 1, &m_colliders_names[12], PRMpointOneDefaults, 0, &PRMunitRange, 0, 0, 1, m_collisionfriction_help, &m_collisionbounce_disable), // Collision Friction
    PRM_Template(PRM_FLT, 1, &m_colliders_names[13], PRMoneDefaults, 0, &m_02R_range, 0, 0, 1, m_scalecolvel_help, &m_enablecollider_disable), // Scale collision velocity
    PRM_Template(PRM_TOGGLE_E, 1, &m_colliders_names[14], PRMzeroDefaults, 0, 0, 0, 0, 1, m_invertcollider_help, &m_invertcollider_disable), // Invert collider
    PRM_Template(PRM_TOGGLE_E, 1, &m_colliders_names[15], PRMzeroDefaults, 0, 0, 0, 0, 1, m_accuratecollider_help, &m_enablecollider_disable), // Accurate collider

    PRM_Template()
};

// Field
PRM_Template 
SOP_YAPS::m_field_parms[] = 
{
    PRM_Template(PRM_TOGGLE, 1, &m_fields_names[1], PRMoneDefaults, 0, 0, 0, 0, 1, m_enablefield_help, 0), // Enable field
    PRM_Template(PRM_TOGGLE_E, 1, &m_fields_names[2], PRMoneDefaults, 0, 0, 0, 0, 1, m_fielduseinput_help, &m_enablefield_disable), // Use third input for field
    PRM_Template(PRM_STRING_OPREF, PRM_TYPE_DYNAMIC_PATH, 1, &m_fields_names[3], PRMzeroDefaults, 0, 0, 0, &PRM_SpareData::sopPath, 1, m_fieldsoppath_help, &m_fieldsoppath_disable), // Field SOP
    PRM_Template(PRM_INT_E, 1, &m_fields_names[4], PRMzeroDefaults, &m_fieldtype_menu, 0, 0, 0, 1, m_fieldtype_help, &m_enablefield_disable), // Field type
    PRM_Template(PRM_ORD_E, 1, &m_fields_names[5], PRMzeroDefaults, &m_fieldbehaviour_menu, 0, 0, 0, 1, m_fieldbehaviour_help, &m_enablefield_disable), // Field Behaviour
    PRM_Template(PRM_STRING, 1, &m_fields_names[6], PRMzeroDefaults, &m_fieldgrp_menu , 0, 0, 0, 1, m_fieldgrp_help, &m_enablefield_disable), // Field Group
    PRM_Template(PRM_FLT, 1, &m_fields_names[7],  PRMoneDefaults, 0, &PRMrolloffRange, 0, 0, 1, m_scalefield_help, &m_enablefield_disable), // Field scale
    PRM_Template(PRM_XYZ, 3, &m_fields_names[8],  m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_fielddir_help, &m_enablefield_disable), // Field directional
    PRM_Template(PRM_INT_E, 1, &m_fields_names[9], PRMzeroDefaults, &m_fieldadvecttype_menu, 0, 0, 0, 1, m_fieldadvecttype_help, &m_enablefield_disable), // Field advect type
    PRM_Template(PRM_INT_E, 1, &m_fields_names[10], PRMzeroDefaults, &m_fieldapply_menu, 0, 0, 0, 1, m_fieldapply_help, &m_fieldapply_disable), // Apply field to
    PRM_Template(PRM_TOGGLE_E, 1, &m_fields_names[11], PRMzeroDefaults, 0, 0, 0, 0, 1, m_fielddistscale_help, &m_enablefield_disable), // Scale field by distance
    PRM_Template(PRM_FLT, 1, &m_fields_names[12],  PRMoneDefaults, 0, &PRMrolloffRange, 0, 0, 1, m_fieldmaxdist_help, &m_fieldmaxdist_disable), // Scale by dist maximum distance
    PRM_Template(PRM_MULTITYPE_RAMP_FLT, NULL, 1, &m_fields_names[13], PRMtwoDefaults, 0, 
            &scaleFieldRampSpare, m_fieldscaleramp_help, &m_fieldscaleramp_disable), // Distance scale ramp
    PRM_Template(PRM_TOGGLE_E, 1, &m_fields_names[14], PRMzeroDefaults, 0, 0, 0, 0, 1, m_invertfield_help, &m_enablefield_disable), // Invert field
    PRM_Template(PRM_TOGGLE_E, 1, &m_fields_names[15], PRMzeroDefaults, 0, 0, 0, 0, 1, m_accuratefield_help, &m_enablefield_disable), // Accurate field

    PRM_Template()
};

//
// Main UI
//
// Persistence reads the "collided" attribute, which State or Collision attributes create
static PRM_Conditional m_collisionattrspersist_disable( "{ collisionattrs == 0 stateattrs == 0 }" );

static PRM_Default m_cachemaxmem_default( 4096 );
static PRM_Range   m_cachemaxmem_range( PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 16384 );
static PRM_Range   m_cachemaxframes_range( PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 1000 );

PRM_Template
SOP_YAPS::myTemplateList[] = {
    // Top layer
    //PRM_Template(PRM_STRING,    1, &PRMgroupName, 0, &SOP_Node::pointGroupMenu),
    PRM_Template(PRM_INT_E,    1, &m_names[0],  &m_defaults[0],  0, 0, 0, 0, 1, m_start_help, 0), // Start Frame
    // Tabs
    PRM_Template(PRM_SWITCHER,	sizeof(m_simSwitcherDefaults) / sizeof(PRM_Default), &m_simSwitcher_names, m_simSwitcherDefaults),
    // Emitters parameters
        PRM_Template(PRM_MULTITYPE_SWITCHER, m_emitter_parms, 1.0,  &m_emitters_names[0], PRMoneDefaults, &PRMfrequency10Range), // Emitter multiparm
    // Colliders parameters
        PRM_Template(PRM_MULTITYPE_SWITCHER, m_collider_parms, 1.0,  &m_colliders_names[0], PRMoneDefaults, &PRMfrequency10Range), // Collider multiparm
    // Fields parameters
        PRM_Template(PRM_MULTITYPE_SWITCHER, m_field_parms, 1.0,  &m_fields_names[0], PRMoneDefaults, &PRMfrequency10Range), // Field multiparm
    // Simulation parameters
        PRM_Template(PRM_DIRECTION,     3, &m_simulation_names[0], &m_simulation_defaults[0], 0, 0, 0, 0, 1, m_gravity_help, 0), // Gravity

        PRM_Template(PRM_TOGGLE_E,      1, &m_simulation_ground_names[0], PRMzeroDefaults, 0, 0, 0, 0, 1, m_useground_help, 0), // Use Ground
        PRM_Template(PRM_TOGGLE_E,      1, &m_simulation_terrain_names[0], PRMzeroDefaults, 0, 0, 0, 0, 1, m_useterrain_help, 0), // Use Terrain
        PRM_Template(PRM_TOGGLE_E,      1, &m_simulation_domain_names[0], PRMzeroDefaults, 0, 0, 0, 0, 1, m_usedomain_help, 0), // Use Domain

        PRM_Template(PRM_SWITCHER,	sizeof(m_simulationWorldCollidersSwitcherDefaults) / sizeof(PRM_Default), &m_simulation_names[1], m_simulationWorldCollidersSwitcherDefaults, 0, 0, 0, 0, 1, 0, (PRM_ConditionalBase*)(&m_simulationworldcollisionsswitch_disable) ), // Simulation World Colliders tabs

        // Ground
        PRM_Template(PRM_FLT,           1, &m_simulation_ground_names[1], PRMzeroDefaults, 0, &PRMdistRange, 0, 0, 1, m_groundheight_help, &m_useground_disable), // Ground Height
        PRM_Template(PRM_ORD_E,         1, &m_simulation_ground_names[2], PRMthreeDefaults, &m_collisionbehaviour_menu, 0, 0, 0, 1, m_groundbehaviour_help, &m_useground_disable), // Ground Behaviour
        PRM_Template(PRM_FLT,           1, &m_simulation_ground_names[3], PRMzeroDefaults, 0, &PRMrolloffRange, 0, 0, 1, m_groundroughness_help, &m_usegroundbounce_disable), // Ground Roughness
        PRM_Template(PRM_FLT,           1, &m_simulation_ground_names[4], &m_simulation_defaults[3], 0, &PRMunitRange, 0, 0, 1, m_groundbounciness_help, &m_usegroundbounce_disable), // Ground Bounciness
        PRM_Template(PRM_FLT,           1, &m_simulation_ground_names[5], PRMpointOneDefaults, 0, &PRMunitRange, 0, 0, 1, m_groundfriction_help, &m_usegroundbounce_disable), // Ground Friction

        // Terrain
        PRM_Template(PRM_STRING_OPREF, PRM_TYPE_DYNAMIC_PATH, 1, &m_simulation_terrain_names[1], PRMzeroDefaults, 0, 0, 0, &PRM_SpareData::sopPath, 1, m_terrainsoppath_help, &m_useterrain_disable), // Terrain SOP
        PRM_Template(PRM_ORD_E,         1, &m_simulation_terrain_names[2], PRMthreeDefaults, &m_collisionbehaviour_menu, 0, 0, 0, 1, m_terrainbehaviour_help, &m_useterrain_disable), // Terrain Behaviour
        PRM_Template(PRM_FLT,           1, &m_simulation_terrain_names[3], PRMzeroDefaults, 0, &PRMrolloffRange, 0, 0, 1, m_terrainroughness_help, &m_useterrain_disable), // Terrain Roughness
        PRM_Template(PRM_FLT,           1, &m_simulation_terrain_names[4], &m_simulation_defaults[3], 0, &PRMunitRange, 0, 0, 1, m_terrainbounciness_help, &m_useterrain_disable), // Terrain Bounciness
        PRM_Template(PRM_FLT,           1, &m_simulation_terrain_names[5], PRMpointOneDefaults, 0, &PRMunitRange, 0, 0, 1, m_terrainfriction_help, &m_useterrain_disable), // Terrain Friction

        // Domain
        PRM_Template(PRM_XYZ, 3, &m_simulation_domain_names[1], m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_domaincenter_help, &m_usedomain_disable), // Domain Origin
        PRM_Template(PRM_XYZ,           3, &m_simulation_domain_names[2], m_zeroVectorDefaults, 0, 0, 0, 0, 1, m_domainrotate_help, &m_usedomain_disable), // Domain Rotate
        PRM_Template(PRM_XYZ,           3, &m_simulation_domain_names[3], m_oneVectorDefaults, 0, 0, 0, 0, 1, m_domainsize_help, &m_usedomain_disable), // Domain Size
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_domain_names[4], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainx_help, &m_usedomain_disable), // +X
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_domain_names[5], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainnegx_help, &m_usedomain_disable), // -X
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_domain_names[6], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainy_help, &m_usedomain_disable), // +Y
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_domain_names[7], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainnegy_help, &m_usedomain_disable), // -Y
        PRM_Template(PRM_TOGGLE_E | PRM_TYPE_JOIN_NEXT,      1, &m_simulation_domain_names[8], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainz_help, &m_usedomain_disable), // +Z
        PRM_Template(PRM_TOGGLE_E,      1, &m_simulation_domain_names[9], PRMoneDefaults, 0, 0, 0, 0, 1, m_domainnegz_help, &m_usedomain_disable), // -Z
        PRM_Template(PRM_ORD_E, 1, &m_simulation_domain_names[10], PRMthreeDefaults, &m_collisionbehaviour_menu, 0, 0, 0, 1, m_domainbehaviour_help, &m_usedomain_disable), // Domain Behaviour
        PRM_Template(PRM_FLT, 1, &m_simulation_domain_names[11], PRMzeroDefaults, 0, &PRMrolloffRange, 0, 0, 1, m_domainroughness_help, &m_usedomainbounce_disable), // Domain Roughness
        PRM_Template(PRM_FLT, 1, &m_simulation_domain_names[12], &m_simulation_defaults[3], 0, &PRMunitRange, 0, 0, 1, m_domainbounciness_help, &m_usedomainbounce_disable), // Domain Bounciness
        PRM_Template(PRM_FLT, 1, &m_simulation_domain_names[13], PRMpointOneDefaults, 0, &PRMunitRange, 0, 0, 1, m_domainfriction_help, &m_usedomainbounce_disable), // Domain Friction


    // Attributes tab
        PRM_Template(PRM_SWITCHER,	sizeof(m_attributesSwitcherDefaults) / sizeof(PRM_Default), &m_attributes_names[0], m_attributesSwitcherDefaults),
        PRM_Template(PRM_TOGGLE_E,      1, &m_attributes_names[1], PRMzeroDefaults, 0, 0, 0, 0, 1, m_stateattrs_help, 0), // State attributes
        PRM_Template(PRM_TOGGLE_E,      1, &m_attributes_names[2], PRMzeroDefaults, 0, 0, 0, 0, 1, m_collisionattrs_help, 0), // Collision attributes
        PRM_Template(PRM_TOGGLE_E,      1, &m_attributes_names[3], PRMoneDefaults, 0, 0, 0, 0, 1, m_collisionattrspersist_help, &m_collisionattrspersist_disable), // Persistent collision attributes
        PRM_Template(PRM_TOGGLE_E,      1, &m_attributes_names[4], PRMzeroDefaults, 0, 0, 0, 0, 1, m_speed_help, 0), // Speed attribute
        // Groups
            PRM_Template(PRM_TOGGLE_E, 1, &m_attributes_names[5],  PRMzeroDefaults, 0, 0, 0, 0, 1, m_justborngrp_help, 0), // Create Just Born Group
            PRM_Template(PRM_TOGGLE_E, 1, &m_attributes_names[6],  PRMzeroDefaults, 0, 0, 0, 0, 1, m_emittersgrp_help, 0), // Create Emitters Groups
            PRM_Template(PRM_STRING, 1, &m_attributes_names[7],  &m_attributes_defaults[0], 0, 0, 0, 0, 1, m_emittersgrpprefix_help, &m_emittersgrpprefix_disable), // Emitters Groups Name Prefix
        // CVEX parameters
    // Solver parameters
        PRM_Template(PRM_INT_E,    1, &m_solver_names[0],  PRMoneDefaults,  0, &m_substeps_range, 0, 0, 1, m_substeps_help, 0), // Substeps
        PRM_Template(PRM_INT,           1, &m_solver_names[1],  PRMzeroDefaults, 0, 0,0, 0, 1, m_seed_help, 0), // Seed
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[2], PRMzeroDefaults, 0, 0, 0, 0, 1, m_ignoremass_help, 0), // Ignore mass
        PRM_Template(PRM_FLT,           1, &m_solver_names[3], PRMoneDefaults, 0, &PRMexpRange, 0, 0, 1, m_mass_help, &m_mass_disable), // Mass
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[4], PRMzeroDefaults, 0, 0, 0, 0, 1, m_ignoredrag_help, 0), // Ignore drag
        PRM_Template(PRM_FLT,           1, &m_solver_names[5], PRMzeroDefaults, 0, &PRMtoleranceRange, 0, 0, 1, m_drag_help, &m_drag_disable), // Drag
        PRM_Template(PRM_FLT,           1, &m_solver_names[6],  PRMpointOneDefaults,  0, &PRMtoleranceRange, 0, 0, 1, m_goalvel_help, 0), // Goal velocity
        PRM_Template(PRM_INT,           1, &m_solver_names[7],  PRMzeroDefaults,  0, &m_maxparticles_range, 0, 0, 1, m_maxparticles_help, 0), // Max # of particles
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[8], PRMzeroDefaults, 0, 0, 0, 0, 1, m_createpartprim_help, 0), // Create particle system primitive
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[9], PRMzeroDefaults, 0, 0, 0, 0, 1, m_nomulti_help, 0), // disable multithreading
        PRM_Template(PRM_ORD_E,         1, &m_solver_names[10],  PRMzeroDefaults,  &m_debug_menu, &m_maxparticles_range, 0, 0, 1, m_debug_help, 0), // Debug
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[11], PRMzeroDefaults, 0, 0, 0, 0, 1, m_outputoutliner_help, 0), // Output outliner
        PRM_Template(PRM_CALLBACK,      1, &m_solver_names[12], PRMzeroDefaults, 0, 0, showOutlinerCallback, 0, 1, m_showoutliner_help, 0), // Show outliner
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[13], PRMzeroDefaults, 0, 0, 0, 0, 1, m_outputprofile_help, 0), // Output profile
        PRM_Template(PRM_SEPARATOR),
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[14], PRMoneDefaults, 0, 0, 0, 0, 1,
                "Keep simulated frames in memory, so going back shows them and the simulation resumes from them", 0), // Cache
        PRM_Template(PRM_INT_E,         1, &m_solver_names[15], PRMzeroDefaults, 0, &m_cachemaxframes_range, 0, 0, 1,
                "Maximum number of frames in the cache, oldest are dropped first. 0: no limit", 0), // Max frames
        PRM_Template(PRM_INT_E,         1, &m_solver_names[16], &m_cachemaxmem_default, 0, &m_cachemaxmem_range, 0, 0, 1,
                "Maximum memory for cached frames in MB, oldest are dropped first. 0: no limit", 0), // Max memory
        PRM_Template(PRM_CALLBACK,      1, &m_solver_names[17], PRMzeroDefaults, 0, 0, clearCacheCallback, 0, 1,
                "Drop every cached frame", 0), // Clear cache
        PRM_Template(PRM_TOGGLE_E,      1, &m_solver_names[18], PRMoneDefaults, 0, 0, 0, 0, 1,
                "Write the cached frame range and memory in the node comment. Turn on Show comment in Network to see it under the node", 0), // Cache comment
    // Visualization parameters
        PRM_Template(PRM_TOGGLE_E, 1, &m_visualization_names[0],  PRMoneDefaults,  NULL,
                0, 0, 0, 1, m_enableguides_help, 0), // Enable guides
        PRM_Template(PRM_INT_E, 1, &m_visualization_names[1],  PRMtenDefaults,  0,
                &PRMdivisionRange, 0, 0, 1, m_groundsize_help, &m_groundsize_disable), // Ground size
        PRM_Template(PRM_INT_E, 1, &m_visualization_names[2],  PRMfiveDefaults,  0,
                &PRMrulerRange, 0, 0, 1, m_grounddiv_help, &m_grounddiv_disable), // Ground divisions
        PRM_Template(PRM_INT_E, 1, &m_visualization_names[3],  PRMthreeDefaults,  0,
                &PRMrulerRange, 0, 0, 1, m_domaindiv_help, &m_domaindiv_disable), // Domain divisions
        PRM_Template(PRM_TOGGLE_E, 1, &m_visualization_names[4],  PRMzeroDefaults,  NULL,
                0, 0, 0, 1, m_enableprevclr_help, 0),  // Enable color preview
        PRM_Template(PRM_INT_E, 1, &m_visualization_names[5],  PRMzeroDefaults,  &m_prevclrattr_menu,
                0, 0, 0, 1, m_prevclrattr_help, &m_enableprevclr_disable), // Preview color attribute
        PRM_Template(PRM_STRING, 1, &m_visualization_names[6],  &m_visualization_defaults[0], &m_prevclrcustomattr_menu, 
                0, 0, 0, 1, m_prevclrcustomattr_help, &m_prevclrcustomattr_disable), // Custom preview attribute
        PRM_Template(PRM_FLT_MINMAX, 2, &m_visualization_names[7],  &m_visualization_defaults[1],  0,
                &PRMrulerRange, 0, 0, 1, m_prevclrattrremap_help, &m_prevclrremap_disable), // Preview attribute remap
        PRM_Template(PRM_INT_E, 1, &m_visualization_names[8],  PRMzeroDefaults,  &m_prevclrramppresets_menu,
                0, rampPresetsCallback, 0, 1, 0, &m_prevclrramp_disable), // Color ramp presets
        PRM_Template(PRM_MULTITYPE_RAMP_RGB, NULL, 1, &m_visualization_names[9], PRMtwoDefaults, 0, 
                &previewColorRampSpare, m_prevclrramp_help, &m_prevclrramp_disable), // Color ramp

    // Version label
    PRM_Template(PRM_SEPARATOR), 
    PRM_Template(PRM_LABEL,    1, &m_names[1],  &m_defaults[1],  0, 0, 0, 
            0, 1, 0, 0), // Version label

    PRM_Template()
};

// Lists of parameters names that force some kind of reset or update in the
// operator
// Parameters that resets the particle system
UT_StringArray SOP_YAPS::resetSystemParmsNames(
        {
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
        "collisionattrspersist",
        "speed",
        "justborngrp",
        "emittersgrp",
        "emittersgrpprefix",
        "seed",
        "ignoremass",
        "mass",
        "ignoredrag",
        "drag",
        "maxparticles",
        //"debug",
        }
);

UT_StringArray SOP_YAPS::resetSystemEmittersParmsNames(
        {
        "enableemitter_#",
        "emituseinput_#",
        "emitsoppath_#",
        "emittype_#",
        "birth_#",
        "emitrandom_#",
        "emitattr_#",
        "life_#",
        "lifevar_#",
        "inheritvel_#",
        "vel_#",
        "var_#",
        "bounciness_#",
        "friction_#",
        "inheritattribs_#",
        "inheritgroups_#",
        "accurateemit_#",
        }
);

UT_StringArray SOP_YAPS::resetSystemCollidersParmsNames(
        {
        "enablecollider_#",
        "collideruseinput_#",
        "collidersoppath_#",
        "collisiontype_#",
        "collisionbehaviour_#",
        "collisiongrp_#",
        "collisionvelgrp_#",
        "collisionthreshold_#",
        "collisionoffset_#",
        "collisionroughness_#",
        "collisionbounciness_#",
        "collisionfriction_#",
        "scalecolvel_#",
        "invertcollider_#",
        "accuratecollider_#",
        }
);

UT_StringArray SOP_YAPS::resetSystemFieldsParmsNames(
        {
        "enablefield_#",
        "fielduseinput_#",
        "fieldsoppath_#",
        "fieldtype_#",
        "fieldbehaviour_#",
        "fieldgrp_#",
        "scalefield_#",
        "fielddir_#",
        "fieldadvecttype_#",
        "fieldapply_#",
        "fielddistscale_#",
        "fieldmaxdist_#",
        "fieldscaleramp_#",
        "invertfield_#",
        "accuratefield_#",
        }
);

// Parameters that resets visualization
UT_StringArray SOP_YAPS::resetVisualizationParmsNames(
        {
        "enableguides",
        "groundsize",
        "grounddiv",
        "domaindiv",
        }
        );

int *
SOP_YAPS::m_offsets = 0;

// Just born group name:
const char  *SOP_YAPS::m_justborngrp_name = "justBorn";




OP_Node *
SOP_YAPS::myConstructor(OP_Network *net, const char *name, OP_Operator *op)
{
    return new SOP_YAPS(net, name, op);
}

SOP_YAPS::SOP_YAPS(OP_Network *net, const char *name, OP_Operator *op)
: SOP_Node(net, name, op),
    m_xformOrder(UT_XformOrder::SRT), m_groundN(0.0, 1.0, 0.0), m_particles_splitrange(0),
    m_guideparmsready(false), m_simdetail(new GU_Detail), m_inputsmodified(false), m_reset(false)
{
    //UT_String nodepath;
    //net->getPathWithSubnet( nodepath );
    //std::cout << std::endl << "YAPS Constructor for node: " << nodepath << "/" << name << std::endl;

    // Make sure that our offsets are allocated.  Here we allow up to 32
    // parameters, no harm in over allocating.  The definition for this
    // function is in OP/OP_Parameters.h
    if (!m_offsets)
        m_offsets = allocIndirect(32);

    // Reset attributes handlers
    resetAttribsHandlers();

    // Init some pointers:
    m_pjustborngrp    = 0;
    m_pParticleSystem = 0;
    m_pDeadParticles_grp = 0;

    // Emitters and fields
    m_emitters.clear();

    // Init some strings

    // Init ramps
    //updateRampFromMultiParm(0, getParm("prevclrramp"), m_prevclrramp_prm);
    //float blue[] = {0, 0, 1, 1};
    //float white[] = {1, 1, 1, 1};
    //m_prevclrramp_prm.setColorAt(0, blue);
    //m_prevclrramp_prm.setColorAt(1, white);
    //updateMultiParmFromRamp(0, m_prevclrramp_prm, getParm("prevclrramp"), false);


    // Domain transforms
    m_domainXform.identity();
    m_domainInverseXform.identity();
    m_domainNoScaleXform.identity();
    m_domainNoScaleInverseXform.identity();
    m_domainOnlyRotXform.identity();
    m_domainOnlyRotInverseXform.identity();

    // Do some fancy stuff
    op->setIconName("DOP_popsolver");
    mySopFlags.setNeedGuide1(true);
    mySopFlags.setNeedGuide2(true);
}

SOP_YAPS::~SOP_YAPS() 
{
    if(m_particles_splitrange != 0)
        delete m_particles_splitrange;

    // Clean arrays
    if( !m_emitters.isEmpty( ) )
    {
        for( int i = 0; i < m_emitters.entries(); i++ )
            delete m_emitters(i);
    }
    if( !m_colliders.isEmpty( ) )
    {
        for( int i = 0; i < m_colliders.entries(); i++ )
            delete m_colliders(i);
    }
}


bool
SOP_YAPS::updateParmsFlags()
{
    return 0;
}

OP_ERROR
SOP_YAPS::cookInputGroups(OP_Context &context, int alone) 
{
    // If we are called by the handle, then "alone" equals 1.  In that
    // case, we have to lock the inputs oursevles, and unlock them
    // before exiting this method.
    if (alone) if (lockInputs(context) >= UT_ERROR_ABORT) return error();

    // The "gdp" variable is only available if we are called from the SOP
    // itself.  So, if we are called by a handle, we have to get the
    // geometry oursevles.
    //GU_Detail	*pgdp = alone ? (GU_Detail *)inputGeo(0, context) : gdp;

    /*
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
    */
    select( GA_GROUP_POINT );

    // This is where we notify our handles (if any) if the inputs have changed.
    //checkInputChanged(0, -1, myDetailGroupPair, pgdp, m_pSourceGrp);

    // If we are called by the handles, then we have to unlock our inputs.
    if (alone)
    {
        destroyAdhocGroups();
        unlockInputs();
    }

    return error();
}


bool
SOP_YAPS::birthParticle(const uint emitterIndex, const double sampleTime, const bool doRandom)
{
    UT_Vector3          particlev(0.0, 0.0, 0.0);

//#ifdef DEBUG
    //std::cout << "Birth particle ..." << std::endl;
//#endif
    // Check current number of particles is less than maximum, otherwise leave this function
    if ((gdp->getNumPoints() < m_maxparticles_prm) || (m_maxparticles_prm == 0)) {
        // Source point offset
        GA_Offset srcptoff = GA_INVALID_OFFSET;
        if(!m_emitters(emitterIndex)->gdp)
        {
            addError(SOP_ERR_INVALID_SRC, "No geometry for emitter");
            return false;
        }
        // Get next source point offset
        if(doRandom)
            // Random emission
            srcptoff = m_emitters(emitterIndex)->gdp->pointOffset(
                    round(SYSrandom(m_seed) * m_emitters(emitterIndex)->gdp->getNumPoints())
                    );
        else
        {
            // Sequence emission
            // Reset point index counter
            if (m_emitters(emitterIndex)->sourceptnum >= m_emitters(emitterIndex)->gdp->getNumPoints())
                m_emitters(emitterIndex)->sourceptnum = 0;
            srcptoff = m_emitters(emitterIndex)->gdp->pointOffset(m_emitters(emitterIndex)->sourceptnum);
            m_emitters(emitterIndex)->sourceptnum++; // Move on to the next source point...
        }
        // Check emission attribute
        if(m_emitters(emitterIndex)->emitattrI_h.isValid())
            if(m_emitters(emitterIndex)->emitattrI_h.get(srcptoff) < 1)
                // Don't emit if emit attribute is integer and is less than 1
                return true;
        if(m_emitters(emitterIndex)->emitattrF_h.isValid()) {
            //std::cout << "Emission prob: " <<  m_emitters(emitterIndex)->emitattrF_h.get(srcptoff) << std::endl;
            if(m_emitters(emitterIndex)->emitattrF_h.get(srcptoff) < SYSfastRandom(m_seed))
                // Don't emit if rand probability is greater than our emit
                // probability
                return true;
        }

        // birth new particle/point
        const GA_Offset ptoff = gdp->appendPointOffset();
        if(m_createpartprim_prm)
            m_pParticleSystem->appendParticle(ptoff);

        // Initialise particle properties/attributes
        if (GAisValid(srcptoff))
        {
            gdp->setPos3(ptoff, m_emitters(emitterIndex)->gdp->getPos3(srcptoff));
            m_emitters(emitterIndex)->refmap.copyValue(GA_ATTRIB_POINT, ptoff, GA_ATTRIB_POINT, srcptoff);
            // Init vel to N if there is no in emitter
            if(!m_emitters(emitterIndex)->hasV && m_emitters(emitterIndex)->hasN)
                m_v_h.set(ptoff, m_N_h.get(ptoff));

            // Add inherit vel and variance
            particlev = m_v_h.get(ptoff);
            particlev *= m_inheritvel_prm(emitterIndex);
            particlev += m_vel_prm(emitterIndex);
            if(m_var_prm(emitterIndex).maxComponent() > 0)
                particlev += UT_Vector3(SYSfastRandomZero(m_seed) * 2,
                        SYSfastRandomZero(m_seed) * 2, SYSfastRandomZero(m_seed) * 2) *
                    m_var_prm(emitterIndex);

        }
        else
        {
            addError(SOP_ERR_INVALID_SRC, "No geometry for emitter");
            return false;
        }

        // Init attributes:
        // Emitter index. Used to refer to attributes based on parameters
        m_emitterindex_h.set( ptoff, emitterIndex );
        // id
        m_id_h.set(ptoff, m_particleIndexIt++);
        // Velocity
        m_v_h.set(ptoff, particlev);
        // Age
        m_age_h.set(ptoff, 0.0);
        // Life
        m_life_h.set(ptoff, SYSmax(m_life_prm(emitterIndex) + 
                    (SYSfastRandomZero(m_seed) * 2 * m_lifevar_prm(emitterIndex)), 
                     0.0));
        // State
        char state = MOVING | BIRTH;
        m_state_h.set(ptoff, state);
        // Put particle in justBorn group if needed
        if (m_justborngrp_prm)
            m_pjustborngrp->addOffset(ptoff);
        // Put particle into groups
        for(int i = 0; i < m_emitters(emitterIndex)->groups.entries(); i++)
        {
            if(m_emitters(emitterIndex)->srcgroups(i)->containsOffset(srcptoff))
                m_emitters(emitterIndex)->groups(i)->addOffset(ptoff);
        }
        if(m_emittersgrp_prm && m_emittersgrps(emitterIndex))
            m_emittersgrps(emitterIndex)->addOffset(ptoff);

    }
    
    return true;
}


bool 
SOP_YAPS::emit (const double sampleTime)
{
    if(m_debug_prm > 2)
        std::cout << "\t- Emit particles ..." << std::endl;
    if( m_outputprofile_prm )
        m_timer.addTiming( "Emit particles" );

    for (int i = 0; i < m_emitters.entries(); i++)
    {
        // Don't emit from empty emitters
        if(!m_emitters(i)->enable || 
                m_emitters(i)->gdp == 0 || 
                !m_emitters(i)->gdp->getNumPoints())
            continue;
        //
        // Birth particles
        //
        uint birthamount = 0;
        //bool randomemit = false;
        // Emit from points
        switch (m_emittype_prm(i))
        {
            case 0:
                // Emit from Points
                birthamount = m_birth_prm(i);
                //randomemit = m_emitrandom_prm(i);
                break;
            case 1: 
                // Emit from all points
                birthamount = m_emitters(i)->gdp->getNumPoints();
                m_emitters(i)->sourceptnum = 0;
                break;
            default:
                // No emission, just in case
                m_emitters(i)->sourceptnum = 0;
                birthamount = 0;
        }
        if(m_debug_prm > 2)
        {
            std::cout << "\t\t- Emitter " << i << " emits " << birthamount << " particles" << std::endl;
        }
        for (int pIt = 0; pIt < birthamount; pIt++)
        {
            if(!birthParticle(i, sampleTime, m_emitrandom_prm(i)))
                return false;
        }
    }

    if( m_outputprofile_prm )
        m_timer.stopTimer( "Emit particles" );

    return true;
}

bool
SOP_YAPS::shouldMultiThread()
{
    return !m_nomulti_prm && !m_outputprofile_prm && m_particles_splitrange->canMultiThread();
}

void
SOP_YAPS::processParticlesSingleThread()
{
    //std::cout << "Using single thread" << std::endl;
    for (GA_Iterator it(m_particles_range); !it.atEnd(); ++it)
    {
        GA_Offset ptOffset = it.getOffset();
        if(!processParticle(ptOffset))
        {
            addError(SOP_ERR_INVALID_SRC, "Error processing particle");
            return;
        }
    }
}

void
SOP_YAPS::processParticlesPartial(const UT_JobInfo &info)
{
#ifdef DEBUG
    /*
     *info.lock();
     *    std::cout << "Job: " << info.job() << std::endl;
     *    GA_Range jobRange = m_particles_splitrange->getJobElementRange(info);
     *    std::cout << "\tStart point:" << jobRange.begin().getIndex() << ", end: " <<  jobRange.end().getIndex() << std::endl;
     *info.unlock();
     */
#endif
    
    for (GA_Iterator it(m_particles_splitrange->getJobElementRange(info)); !it.atEnd(); ++it)
    {
        GA_Offset ptOffset = it.getOffset();
        if(!processParticle(ptOffset, &info))
        {
            addError(SOP_ERR_INVALID_SRC, "Error processing particle");
            return;
        }
    }
}

bool
SOP_YAPS::processParticle(const GA_Offset ptOffset, const UT_JobInfo *info)
{
    if( m_outputprofile_prm )
        m_timer.resumeTimer( "Update particles" );

    ParticleProperties properties;
    updateParticleProperties(properties, ptOffset);

    //
    // Check for fields that modifies particle state
    //
    for( int i = 0; i < m_fields.entries(); i++ ) {
        if( !m_fields( i )->isEnable() || !m_fields( i )->isStateField() || 
                SYSequalZero( m_fields( i )->getFieldScale() ) )
            continue;
        m_fields( i )->solveField( properties );
    }

    //
    // Age, life and death
    //
    if (properties.age >= properties.life)
    {
        m_pDeadParticles_grp->addOffset(ptOffset); // The particle should die!
        properties.state |= DEATH;
        updateParticleAttributes(properties, ptOffset, info);
        return true;
    }
    if((properties.state & BIRTH) == BIRTH && properties.age > (m_tinc * 1.1))
    {
        properties.state &= ~BIRTH; 
    }
    if( m_outputprofile_prm )
        m_timer.stopTimer( "Update particles" );
    //if((properties.state & BIRTH) == BIRTH)
    //std::cout << "Particle " << i << " is just born" << std::endl;

    //
    // Update forces and velocities from fields. Apply drag
    //
    if ((properties.state & MOVING) == MOVING)
    {
        // Sample all force fields
        //
        // Gravity is special, it parameter value represent the
        // acceleration directly. It is update in initTimeStep().
        if( m_outputprofile_prm )
            m_timer.resumeTimer( "Update particles forces" );

        properties.vel -= m_goalvel_prm; // remove to goal vel

        // Check fields that modifies any of the next properties:
        // vel
        // force
        // drag
        for( int i = 0; i < m_fields.entries(); i++ )
        {
            if( !m_fields( i )->isEnable() || !m_fields( i )->isMotionField() || 
                    SYSequalZero( m_fields( i )->getFieldScale() ) )
                continue;
            m_fields( i )->solveField( properties );
        }

        properties.vel += m_gravity + ( m_tinc * (properties.force / properties.mass) ); // Forces
        if(!m_ignoredrag_prm && properties.drag) // Drag
            properties.vel *= SYSexp(-(properties.drag / properties.mass) * m_tinc);
        properties.vel += m_goalvel_prm; // Add goal vel

        if( m_outputprofile_prm )
            m_timer.stopTimer( "Update particles forces" );
    }

    //
    // Advect particles
    //
    if ((properties.state & MOVING) == MOVING)
    {
        properties.pos += m_tinc * properties.vel;
        //std::cout << "Particle " << properties.id << " with vel: (" << properties.vel << ") and force (" << properties.force << "), new position: (" << properties.pos << ")" << std::endl;
    }

    //
    // Collisions
    //
    bool hasCollided = false; // Is already collided with something
    if ((properties.state & MOVING) == MOVING) {
        if( m_outputprofile_prm )
            m_timer.resumeTimer( "Solve particles collisions" );
        // Ground
        if(!hasCollided && m_useground_prm && 
                solveGroundCollision(properties, m_groundheight_prm))
        {
            hasCollided = true;
        }
        // Terrain
        if(!hasCollided && m_useterrain_prm && solveTerrainCollision(properties))
        {
            hasCollided = true;
        }
        
        // Domain
        if(!hasCollided && m_usedomain_prm && solveDomainCollision(properties))
        {
            hasCollided = true;
        }
        // Collision fields
        if( !hasCollided && m_colliders.entries() > 0 )
        {
            for( int i = 0; i < m_colliders.entries(); i++ )
            {
                if( !m_colliders( i )->isEnable() )
                    continue;
                if(  m_colliders( i )->solveField( properties ) )
                {
                    hasCollided = true;
                    break;
                }
            }
        }

        if( m_outputprofile_prm )
            m_timer.stopTimer( "Solve particles collisions" );
    }


    //
    // Update attributes and state
    //
    if( m_outputprofile_prm )
        m_timer.resumeTimer( "Update particles" );

    if (hasCollided)
        properties.state |= COLLIDED; // Set
    else
        properties.state &= ~COLLIDED;  // Unset
    if ((properties.state & DEATH) == DEATH)
        m_pDeadParticles_grp->addOffset(ptOffset); // The particle should die!

    updateParticleAttributes(properties, ptOffset, info);
    if( m_outputprofile_prm )
        m_timer.stopTimer( "Update particles" );

    return true;
}

bool
SOP_YAPS::timeStep(double sampleTime)
{
    //GEO_ParticleVertex	*pvtx, *next = 0;

    // Initialise data for time step
    initTimeStep();

    //
    // Emit particles
    //
    if(!emit(sampleTime))
        return false;

    //
    // Process particles
    //
    if(m_debug_prm > 2)
    {
        std::cout << "\t- Process particles ..." << std::endl;
    }
    // Init ranges:
    m_particles_range = gdp->getPointRange();
    m_particles_splitrange = new GA_SplittableRange(m_particles_range);


    processParticles();
    if(error() >= UT_ERROR_ABORT)
        return false;

    //
    // Remove death particles
    //
    if( m_outputprofile_prm )
        m_timer.resumeTimer( "Update particles" );
    if(m_debug_prm > 2)
    {
        std::cout << "\t- Kill particles ..." << std::endl;
    }
    gdp->destroyPointOffsets(GA_Range(*m_pDeadParticles_grp));
    if( m_outputprofile_prm )
        m_timer.stopTimer( "Update particles" );

    // Clear range
    delete m_particles_splitrange;

    return true;
}

bool 
SOP_YAPS::timeStepGarbageCollector( const unsigned sample, const bool force )
{
    // For non accurate elements we only release stuff if we are at the last subsample
    // For accurate elements we release stuff always.
    if( !releaseEmitters( sample, force ) )
        return error();

    if( !releaseColliders( sample, force ) )
        return error();

    return true;
}


void 
SOP_YAPS::resetAttribsHandlers ()
{
    m_emitterindex_h.clear();
    m_v_h.clear();
    m_id_h.clear();
    m_age_h.clear();
    m_life_h.clear();
    m_state_h.clear();
    m_born_h.clear();
    m_stuck_h.clear();
    m_collided_h.clear();
    m_split_h.clear();
    m_hascollided_h.clear();
    m_colN_h.clear();
    m_speed_h.clear();
    m_N_h.clear();
    m_mass_h.clear();
    m_drag_h.clear();
    m_bounciness_h.clear();
    m_friction_h.clear();
}


/** 
 * Init particle system
 * Reset GDP and all local data related to the particle system itself.
 */
bool
SOP_YAPS::initSystem(OP_Context &context)
{
//#ifdef DEBUG
    //std::cout << "Init particle system ..." << std::endl;
//#endif
    if(m_outputprofile_prm)
        m_timer.reset("Reset system");

    //
    // Init GDP
    //
    //Lazily rebuild GDP until first sim step
    if (!gdp) 
        gdp = new GU_Detail;

    gdp->clearAndDestroy();
    if(m_createpartprim_prm)
    {
        m_pParticleSystem = (GEO_PrimParticle *)gdp->appendPrimitive(GEO_PRIMPART);
        m_pParticleSystem->clearAndDestroy();
    }

    //
    // Internal data
    //
    m_particleIndexIt = 0;
    m_seed = m_seed_prm;   // was never initialised: the Seed parameter had no effect

    //
    // Particles attributes
    //
    resetAttribsHandlers();
    m_emitterindex_h = GA_RWHandleI( gdp->addIntTuple( GA_ATTRIB_POINT, GA_SCOPE_PRIVATE, "emitterindex", 1, GA_Defaults(0), 0, 0, GA_STORE_INT8 ) );
    m_id_h = GA_RWHandleI(gdp->addIntTuple(GA_ATTRIB_POINT, "id", 1, GA_Defaults(-1), 0, 0, GA_STORE_INT64));
    m_v_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, "v", 3, GA_Defaults(0.0), 0, 0, GA_STORE_REAL16));
    if (m_v_h.isValid())
        m_v_h.getAttribute()->setTypeInfo(GA_TYPE_VECTOR);
    m_life_h = GA_RWHandleF(gdp->addFloatTuple(GA_ATTRIB_POINT, "life", 1, GA_Defaults(0.0), 0, 0, GA_STORE_REAL16));
    m_age_h = GA_RWHandleF(gdp->addFloatTuple(GA_ATTRIB_POINT, "age", 1, GA_Defaults(0.0), 0, 0, GA_STORE_REAL16));
    m_state_h = GA_RWHandleI(gdp->addIntTuple(GA_ATTRIB_POINT, "pstate", 1, GA_Defaults(0), 0, 0, GA_STORE_INT8));
    // Mass and drag

    // States
    if(m_stateattrs_prm) {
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
    else {
        m_born_h.clear();
        m_dead_h.clear();
        m_stuck_h.clear();
        m_collided_h.clear();
        m_split_h.clear();
    }
    // Collision
    if(m_collisionattrs_prm)
    {
        if(!m_stateattrs_prm)
            m_collided_h = GA_RWHandleI(gdp->addIntTuple(
                        GA_ATTRIB_POINT, "collided", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
        m_hascollided_h = GA_RWHandleI(gdp->addIntTuple( GA_ATTRIB_POINT, "hascollided", 1, GA_Defaults(0), 0, 0, GA_STORE_BOOL));
        m_colN_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, "colN", 3, GA_Defaults(0.0), 0, 0, GA_STORE_REAL16 ));
        if (m_colN_h.isValid())
            m_colN_h.getAttribute()->setTypeInfo(GA_TYPE_NORMAL);
        m_colP_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, "colP", 3, GA_Defaults(0.0), 0, 0, GA_STORE_REAL16 ));
        if (m_colP_h.isValid())
            m_colP_h.getAttribute()->setTypeInfo(GA_TYPE_POINT);
        m_colUVW_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, "colUVW", 3, GA_Defaults(0.0), 0, 0, GA_STORE_REAL16));
        if (m_colUVW_h.isValid())
            m_colUVW_h.getAttribute()->setTypeInfo(GA_TYPE_TEXTURE_COORD);
    }
    else
    {
        if(!m_stateattrs_prm)
            m_collided_h.clear();
        m_hascollided_h.clear();
        m_colN_h.clear();
    }
    // Misc
    if(m_speed_prm)
        m_speed_h = GA_RWHandleF(gdp->addFloatTuple(GA_ATTRIB_POINT, "speed", 1));
    else
        m_speed_h.clear();
    if(m_enableprevclr_prm)
    {
        m_srcclr_h.clear();
        m_prevattrf_h.clear();
        m_prevattrv_h.clear();
        m_prevclr_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, "Cd", 3, GA_Defaults(0.0), 0, 0, GA_STORE_REAL16));
        if (m_prevclr_h.isValid())
            m_prevclr_h.getAttribute()->setTypeInfo(GA_TYPE_COLOR);
    }


    //
    // Groups
    //
    m_pDeadParticles_grp = gdp->createInternalElementGroup(GA_ATTRIB_POINT);
    if (m_justborngrp_prm)
    {
        if (gdp->findPointGroup(m_justborngrp_name) == 0)
            m_pjustborngrp = gdp->newPointGroup(m_justborngrp_name, false);
    }
    else
    {
        m_pjustborngrp = gdp->findPointGroup(m_justborngrp_name);
        if(m_pjustborngrp != 0)
        {
            m_pjustborngrp->clear();
            gdp->destroyPointGroup(m_justborngrp_name);
            m_pjustborngrp = 0;
        }
    }
    // Reset emitters groups
    m_emittersgrps.clear();

    //
    // Init outliner
    //
    m_outliner.clear();
    UT_String buf;
    this->getFullPath(buf); 
    double       curframe = context.getFrame();

    m_outliner.sprintf("Outliner for simulation %s:\n", buf.buffer());
    buf.sprintf("Start frame/time: %.2f / %.2f\n", curframe, m_now);
    m_outliner += buf;
    buf.sprintf("Step increment: %.2f\n", chman->getSampleStep());
    m_outliner += buf;
    buf.sprintf("Time increment: %.2f\n", m_tinc);
    m_outliner += buf;

    //
    // Reset
    //
    // Next operations are only done when a system reset is needed.
    //m_reset = m_nowframe == m_start_prm;
    
    //
    // Add emitters
    //
    if(m_reset)
        if(!addEmitters( context ))
            return false;

    //
    // Add colliders
    //
    if(m_reset)
        if(!addColliders( context ))
            return false;

    //
    // Add Fields
    //
    if(m_reset)
        if(!addFields( context ))
            return false;

    //
    // Add Fields
    //
    if(m_reset)
        if(!addTerrain( context ))
            return false;

    // The cache is not cleared here: going back to the start frame doesn't
    // change the simulation. cookMySop() resets it when something does.


    // Show outliner
    if (m_reset && m_outputoutliner_prm)
    {
        m_outliner.hardenIfNeeded();
        std::cout << m_outliner.buffer() << std::endl << std::endl;
    }

    if(m_outputprofile_prm)
    {
        UT_String results;
        m_timer.getResultsAsString(results);
        std::cout << std::endl << "Simulation profile:" << std::endl;
        std::cout << results.nonNullBuffer() << std::endl << std::endl;
    }


    return true;

}

namespace {
/// For the length of a cook, point the SOP's gdp at the node's own simulation
/// detail; on the way out (every return path) restore the output detail and
/// copy the simulation into it.
struct SimDetailScope
{
    GU_Detail *&gdpRef;
    GU_Detail  *out;
    GU_Detail  *sim;
    SOP_YAPS   *sop;
    SimDetailScope( GU_Detail *&g, GU_Detail *s, SOP_YAPS *node )
        : gdpRef( g ), out( g ), sim( s ), sop( node )
    {
        gdpRef = sim;
    }
    ~SimDetailScope()
    {
        gdpRef = out;
        if( out && sim )
            out->duplicate( *sim );
        sop->updateCacheComment();
    }
};
}

OP_ERROR
SOP_YAPS::cookMySop(OP_Context &context)
{
    // Simulate in our own detail, not in the output one (see m_simdetail)
    SimDetailScope simScope( gdp, m_simdetail.get(), this );

    /// Inputs changed flags
    ResetFlags   parmsdirty;
    /// Control user interruptions
    UT_Interrupt *pBoss = UTgetInterrupt();
    int          opId;
    OP_Context   start_context( context ); /// Frame start time context
    OP_Context   end_context( context ); /// Frame end time context
    OP_Context   start_cur_context( context ); /// Sample start time context
    OP_Context   end_cur_context( context ); /// Sample end time context
    OP_Context   aux_cur_context( context ); /// Sample aux time context



    // Before we do anything, we must lock our inputs.  Before returning,
    //	we have to make sure that the inputs get unlocked.
    if (lockInputs(context) >= UT_ERROR_ABORT)
        return error();

    // Get current time and init
    // Now, indicate that we are time dependent (i.e. have to cook every
    //	time the current frame changes).
    OP_Node::flags().setTimeDep(1);

    // Grab channel and command manager to get time info
    chman  = OPgetDirector()->getChannelManager();
    cmdman = OPgetDirector()->getCommandManager();
    // Current time, frame and time increment
    m_now      = context.getTime();
    m_nowframe = context.getFrame();
    // Update parameters:
    m_parmsdirty = updateParametersValues( m_now );
    m_guideparmsready = true;
    // Test parms dirtiness
    cacheParmValues( context );
    m_tinc       = (chman->getSecsPerSample() * chman->getSampleStep()) / m_substeps_prm;
    start_context.setTimeDep( true );
    end_context.setTimeDep( true );

    // Start profiler
    if(m_outputprofile_prm)
    {
        m_timer.reset();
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


    //std::cout << "Reset conditions:" << std::endl;
    //std::cout << "Time: " <<  int( m_nowframe <= m_start_prm ) << std::endl;
    //std::cout << "Gdp Initialised? " <<  !isGdpCorrectlyInitialised() << std::endl;
    //std::cout << "Parms Dirty? " <<  m_parmsdirty.system << std::endl;

    // Cached frames belong to one run of the simulation: drop them when a
    // parameter or an input that changes the result has changed
    // An upstream edit changes the simulation like one of our own reset
    // parameters: same "Simulation needs reset" state and node colour
    if( m_inputsmodified )
        m_parmsdirty.system = true;
    if( m_parmsdirty.system || m_parmsdirty.visualization || m_inputsmodified )
    {
        if( m_debug_prm > 0 && !m_cache.isEmpty() )
            std::cout << "Cache reset: " << ( m_inputsmodified ? "input modified" : "parameter changed" ) << std::endl;
        m_cache.reset();
        m_inputsmodified = false;
    }

    // Check if simulation needs to be reseted because some parameter changed
    if( m_nowframe > m_start_prm && m_parmsdirty.system ) {
        std::cout << "Force system reset state" << std::endl;
        addWarning( SOP_MESSAGE, "Simulation needs reset" );
        m_reset = true;
        setColor( m_reset_clr );
        unlockInputs();
        return error();
    }

    /*
    bool emitterchanged;
    useInputSource(EMITTER, emitterchanged, false);
    if( emitterchanged ) {
        std::cout << "DEBUG - Emitter geo has changed!!!!" << std::endl;
    }
    */



    //
    // Init particle system or solve it
    //
    
    // (Re)register the sources the cache depends on; init above may have
    // changed them. Upstream edits then call sourcesModified().
    registerSources();

    //
    // Moving to another frame than the simulated one: use the cache, or start
    // again if going back to a frame that isn't cached.
    //
    bool simulateFromStart = false;
    if( m_nowframe > m_start_prm && !m_parmsdirty.system )
    {
        const int target  = int( SYSrint( m_nowframe ) );
        const int current = int( chman->getFrame( m_lastCookTime ) );
        int cached;
        if( target != current )
        {
            if( m_cachesim_prm && m_cache.latestAtOrBefore( target, cached ) &&
                    ( cached > current || target < current ) )
            {
                if( m_debug_prm > 0 )
                    std::cout << "Restore cached frame " << cached << std::endl;
                UT_String why;
                if( !restoreFromCache( cached, why ) )
                {
                    UT_String msg;
                    msg.sprintf( "Can't restore frame %d from the cache: %s", cached, why.c_str() );
                    addError( SOP_MESSAGE, msg.c_str() );
                    unlockInputs();
                    return error();
                }
            }
            else if( target < current )
                simulateFromStart = true; // the old SOP showed the last frame instead
        }
    }

    //
    // Reset particle system
    //
    if (m_nowframe <= m_start_prm || !isGdpCorrectlyInitialised() || m_parmsdirty.system || simulateFromStart )
    {
        // Output simulation main settings
        if (m_debug_prm > 0)
        {
            std::cout << std::endl << "################################################################" << std::endl;
            UT_String path;
            this->getFullPath(path); 
            std::cout << std::endl << "Start simulation for " << path << std::endl;
        }
        // Reset time, init system
        m_lastCookTime = chman->getTime(m_start_prm);
        start_context.setTime( m_lastCookTime );
        m_now      = start_context.getTime();
        m_nowframe = start_context.getFrame();
        m_reset = true;
        if (!initSystem(start_context))
            return error();
        m_reset=false;
        setColor( m_init_clr );
        registerSources(); // emitters/colliders/fields were rebuilt
    }

    // Check if simulation needs to be computed:
    if( m_reset ) {
        std::cout << "Keep system reset state" << std::endl;
        addWarning( SOP_MESSAGE, "Simulation needs reset" );
        unlockInputs();
        return error();
    }

    //
    // Solve particle system
    //
    if(pBoss->opStart("YAPS starting simulation ...", 0, 0, &opId))
    {
        // This op caller is what allows op: style paths inside
        // the CVEX context to properly set up dependencies to ourselves
        // Ie, if you refer to a point cloud on another SOP, this
        // SOP needs to recook when the referred to SOP is coooked.
        //OP_Caller caller( this, context.getContextOptionsStack(), context.getContextOptions() ) ;
        OP_Caller caller( this, start_context.getContextOptionsStack(), start_context.getContextOptions() ) ;


        // Set precision for float number printing in cout
        //std::cout << std::fixed << std::setprecision(6);
        //while(m_lastCookTime < m_now)
        // Convert to frames is more secure, sometimes I got time with periodic
        // decimal values that are difficult to compare
        while(chman->getFrame( m_lastCookTime ) < chman->getFrame( m_now ) )
        {
            //std::cout << "Last cooked time: " << m_lastCookTime << ", Now time: " << m_now << std::endl;
            //std::cout << "Last cooked frame: " << chman->getFrame( m_lastCookTime ) << ", Now frame: " << chman->getFrame( m_now ) << std::endl;
            if(m_debug_prm > 1)
            {
                std::cout << std::endl << "->Start simulation step at frame/time: " << chman->getFrame(m_lastCookTime) 
                    << "/" << m_lastCookTime << std::endl;
            }
            // Progress and cooking interruption
            UT_AutoInterrupt        progress("Solving particles ...", pBoss);
            //UT_AutoInterrupt        progress("Solving particles ...");
            if(m_outputprofile_prm)
            {
                UT_String profile_event;
                profile_event.sprintf("Solving Frame %d", chman->getFrame(m_lastCookTime));
                m_timer.reset(profile_event.steal());
                m_timer.addTiming( "Update particles" );
                m_timer.stopTimer( "Update particles" );
                m_timer.addTiming( "Update particles forces" );
                m_timer.stopTimer( "Update particles forces" );
                m_timer.addTiming( "Solve particles collisions" );
                m_timer.stopTimer( "Solve particles collisions" );
            }

            //
            // Init this frame cache.
            //
            // TODO: cache frame initialisation should be in a different
            // function.
            /*
            exint latest_cache_idx;
            GU_Detail *cache_elm = new GU_Detail;
            // TODO: todo create particle system prim if neded
            latest_cache_idx = m_cache.append();
            m_cache[latest_cache_idx].allocateAndSet( cache_elm, true );
            */


            // Update contexts
            start_context.setTime( m_lastCookTime );
            end_context.setTime( m_lastCookTime + ( m_tinc * m_substeps_prm ) );
            for (m_sample = 0; m_sample < m_substeps_prm; m_sample++)
            {
                UT_String label;
                label.sprintf("Solving step %d", m_sample+1);
                UT_AutoInterrupt        stepprogress(label.buffer(), pBoss);

                if(m_debug_prm > 1)
                {
                    std::cout << std::endl << "\t->Solve substep " << m_sample << " at frame/time: " << chman->getFrame(m_lastCookTime) 
                        << "/" << m_lastCookTime << std::endl;
                }
                // Update current contexts
                context.setTime(m_lastCookTime);
                start_cur_context.setTime( m_lastCookTime );
                end_cur_context.setTime( m_lastCookTime + m_tinc );
                aux_cur_context.setTime( m_lastCookTime + (m_tinc*.5) ); // Middle sample
                //aux_cur_context.setTime( m_lastCookTime - m_tinc );
                //if( aux_cur_context.getFrame( ) < m_start_prm )
                    //aux_cur_context.setTime( m_lastCookTime );
                // Update parameters:
                parmsdirty = updateParametersValues(m_lastCookTime );
                // Test parms dirtiness
                cacheParmValues( context );

                //
                // Update inputs (emitters, colliders, fields ...)
                //
                if( !updateEmitters( m_sample, start_context, &start_cur_context ) )
                {
                    return error();
                }
                if( !updateColliders( start_context, end_context, m_sample, &start_cur_context, 
                            &end_cur_context, &aux_cur_context ) )
                {
                    return error();
                }
                if( !updateFields( start_context, end_context, m_sample, &start_cur_context, 
                            &end_cur_context, &aux_cur_context ) )
                {
                    return error();
                }

                if ( !updateTerrain ( start_context, end_context ) ) {
                    return error();
                }


                //
                // Simulation step
                //
                timeStep(m_lastCookTime);
                if(stepprogress.wasInterrupted())
                    break;

                // Release simulation step resources
                if( !timeStepGarbageCollector( m_sample ) )
                {
                    return error();
                }

                // Update cooking time
                m_lastCookTime += m_tinc;



            }
            //
            // Save result to cache
            //
            //m_cache[latest_cache_idx].gdpNC()->mergePoints( *gdp );
            //m_cache[latest_cache_idx].gdp()->info( std::cout, 15, true );
            if( m_cachesim_prm )
            {
                SimState state;
                saveSimState( state );
                m_cache.store( int( chman->getFrame( m_lastCookTime ) ), *gdp, state );
            }

            // Output profile
            if(m_outputprofile_prm)
            {
                UT_String results;
                m_timer.getResultsAsString(results);
                std::cout << std::endl << "Simulation profile:" << std::endl;
                std::cout << results.nonNullBuffer() << std::endl << std::endl;
                std::cout << "Memory usage: " << gdp->getMemoryUsage(true) << std::endl;
            }
            if(progress.wasInterrupted())
                break;

            // Set Sim color
            setColor( m_sim_clr );

        }
    }
    pBoss->opEnd(opId);
    // Highlight all the birthed particles.  This call also clears the
    // selection at the beginning.  The argument "GU_SPoint" indicates
    // that we want a point selection.
    select( GA_GROUP_POINT );
    // Save last cook time
    //m_lastCookTime = m_now;
    context.setTime(m_now);

    unlockInputs();
    return error();
}

OP_ERROR	
SOP_YAPS::cookMyGuide1(OP_Context &context)
{
    // Init guide geo
    if (lockInputs(context) >= UT_ERROR_ABORT) return error();
    //float now = context.getTime();
    if( !myGuide1 )
        return error();
    myGuide1->clearAndDestroy();
    // Guides read parameter values cached by cookMySop(). When a scene loads,
    // the viewport can ask for guides before the first cook, and the
    // uninitialised values crashed meshGrid().
    if( !m_guideparmsready ) {
        unlockInputs();
        return error();
    }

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
SOP_YAPS::cookMyGuide2(OP_Context &context)
{
//#ifdef DEBUG
    //std::cout << "Init cook guide 2 ..." << std::endl;
//#endif
    //UT_Matrix4 xform;
    // Init guide geo
    if (lockInputs(context) >= UT_ERROR_ABORT) return error();
    //float now = context.getTime();
    if( !myGuide2 )
        return error();
    myGuide2->clearAndDestroy();
    if( !m_guideparmsready ) {
        unlockInputs();
        return error();
    }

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
        // Add colliders bboxes
        UT_BoundingBox bbox;
        for(int i = 0; i < m_colliders.entries(); i++)
        {
            if(!(m_colliders( i )->isEnable(  ) && m_enablecollider_prm(i)))
                continue;
            if( !m_colliders( i )->isValid() )
                continue;
            if( m_colliders( i )->getBBox( bbox ) ) {
                GU_Detail box;
                box.cube( bbox.xmin(), bbox.xmax(), bbox.ymin(), bbox.ymax(), bbox.zmin(), bbox.zmax(), 
                        0, 0, 0, 0, 1);
                myGuide2->merge( box );
            }

        }
        // Add fields bboxes
        for(int i = 0; i < m_fields.entries(); i++)
        {
            if(!(m_fields( i )->isEnable(  ) && m_enablefield_prm(i)))
                continue;
            if( !m_fields( i )->isValid() )
                continue;
            GU_Detail box;
            m_fields( i )->getBBox( bbox );
            box.cube( bbox.xmin(), bbox.xmax(), bbox.ymin(), bbox.ymax(), bbox.zmin(), bbox.zmax(), 
                    0, 0, 0, 0, 1);

            myGuide2->merge( box );
        }
    }



    unlockInputs();
    return error();
}

const char *
SOP_YAPS::inputLabel(unsigned inum) const
{
    switch (inum)
    {
        case 0: return "Particle Source Geometry";
        case 1:	return "Collision Volumes";
        case 2:	return "Field Volumes";
    }
    return "Unknown source";
}

int
SOP_YAPS::isRefInput(unsigned inum) const
{
    switch (inum)
    {
        case 0: return 0;
        case 1:	return 1;
        case 2:	return 1;
    }
    return 0;
}

void
SOP_YAPS::initTimeStep()
{
    // Gravity
    m_gravity.assign(m_gravity_prm[0] * m_tinc, m_gravity_prm[1] * m_tinc, m_gravity_prm[2] * m_tinc);
    // Reset groups
    // Dead group
    m_pDeadParticles_grp->clear();
    // Just born group
    m_pjustborngrp = gdp->findPointGroup(m_justborngrp_name);
    if(m_pjustborngrp != 0)
    {
        m_pjustborngrp->clear();
    }
}


bool
SOP_YAPS::rebindSimDetail (UT_String &why)
{
    if( m_debug_prm > 1 )
        std::cout << "\t- Rebinding particle attributes" << std::endl;

    // Rebind a handle to the attribute of the same name in the new detail.
    // Required attributes must exist; optional ones are rebound only if they
    // were in use, and cleared if missing.
    bool ok = true;
    auto rebind = [&]( auto &h, GA_AttributeScope scope, const char *name, bool required )
    {
        if( !required && !h.isValid() )
            return;
        GA_Attribute *attr = gdp->findAttribute( GA_ATTRIB_POINT, scope, UT_StringRef( name ) );
        if( !attr ) // a copy may not keep the scope
            attr = gdp->findAttribute( GA_ATTRIB_POINT,
                    scope == GA_SCOPE_PRIVATE ? GA_SCOPE_PUBLIC : GA_SCOPE_PRIVATE, UT_StringRef( name ) );
        h.bind( attr );
        if( required && !h.isValid() && ok )
        {
            ok = false;
            why.sprintf( "point attribute '%s' is missing", name );
        }
    };
    rebind( m_emitterindex_h, GA_SCOPE_PRIVATE, "emitterindex", true );
    rebind( m_id_h,           GA_SCOPE_PUBLIC,  "id",           true );
    rebind( m_v_h,            GA_SCOPE_PUBLIC,  "v",            true );
    rebind( m_life_h,         GA_SCOPE_PUBLIC,  "life",         true );
    rebind( m_age_h,          GA_SCOPE_PUBLIC,  "age",          true );
    rebind( m_state_h,        GA_SCOPE_PUBLIC,  "pstate",       true );
    if( !ok )
        return false;
    rebind( m_born_h,         GA_SCOPE_PUBLIC, "born",        false );
    rebind( m_dead_h,         GA_SCOPE_PUBLIC, "dead",        false );
    rebind( m_stuck_h,        GA_SCOPE_PUBLIC, "stuck",       false );
    rebind( m_collided_h,     GA_SCOPE_PUBLIC, "collided",    false );
    rebind( m_split_h,        GA_SCOPE_PUBLIC, "split",       false );
    rebind( m_hascollided_h,  GA_SCOPE_PUBLIC, "hascollided", false );
    rebind( m_colN_h,         GA_SCOPE_PUBLIC, "colN",        false );
    rebind( m_colP_h,         GA_SCOPE_PUBLIC, "colP",        false );
    rebind( m_colUVW_h,       GA_SCOPE_PUBLIC, "colUVW",      false );
    rebind( m_speed_h,        GA_SCOPE_PUBLIC, "speed",       false );
    rebind( m_N_h,            GA_SCOPE_PUBLIC, "N",           false );
    rebind( m_mass_h,         GA_SCOPE_PUBLIC, "mass",        false );
    rebind( m_drag_h,         GA_SCOPE_PUBLIC, "drag",        false );
    rebind( m_bounciness_h,   GA_SCOPE_PUBLIC, "bounciness",  false );
    rebind( m_friction_h,     GA_SCOPE_PUBLIC, "friction",    false );
    rebind( m_prevclr_h,      GA_SCOPE_PUBLIC, "Cd",          false );
    rebind( m_srcclr_h,       GA_SCOPE_PUBLIC, "srcCd",       false );
    rebind( m_prevattrf_h,    GA_SCOPE_PUBLIC, m_prevclrcustomattr_prm.buffer(), false );
    rebind( m_prevattrv_h,    GA_SCOPE_PUBLIC, m_prevclrcustomattr_prm.buffer(), false );

    // Legacy particle primitive
    if( m_pParticleSystem )
    {
        m_pParticleSystem = 0;
        for( GA_Iterator it( gdp->getPrimitiveRange() ); !it.atEnd(); ++it )
        {
            GA_Primitive *prim = gdp->getPrimitive( *it );
            if( prim->getTypeId() == GA_PRIMPART )
            {
                m_pParticleSystem = (GEO_PrimParticle *)prim;
                break;
            }
        }
        if( !m_pParticleSystem )
        {
            why = "the particle system primitive is missing";
            return false;
        }
    }

    // Groups
    m_pDeadParticles_grp = gdp->createInternalElementGroup( GA_ATTRIB_POINT );
    if( m_pjustborngrp )
        m_pjustborngrp = gdp->findPointGroup( m_justborngrp_name );
    for( int i = 0; i < m_emittersgrps.entries(); i++ )
    {
        if( !m_emittersgrps( i ) )
            continue;
        UT_String name;
        name.sprintf( "%s%d", m_emittersgrpprefix_prm.buffer(), i );
        m_emittersgrps( i ) = gdp->findPointGroup( name.buffer() );
    }

    // Emitter attribute maps: their destination is the output detail
    for( int i = 0; i < m_emitters.entries(); i++ )
    {
        if( !m_emitters( i ) || !m_emitters( i )->gdp )
            continue;
        m_emitters( i )->refmap.clear();
        if( !updateEmitter( i ) )
        {
            why.sprintf( "emitter %d can't map its attributes", i + 1 );
            return false;
        }
    }

    return true;
}

void
SOP_YAPS::saveSimState (SimState &state) const
{
    state.nextId = m_particleIndexIt;
    state.seed = m_seed;
    state.emitterSrcPt.clear();
    for( int i = 0; i < m_emitters.entries(); i++ )
        state.emitterSrcPt.append( m_emitters( i ) ? m_emitters( i )->sourceptnum : 0 );
    state.colliderSeeds.clear();
    for( int i = 0; i < m_colliders.entries(); i++ )
        state.colliderSeeds.append( m_colliders( i ) ? m_colliders( i )->getSeed() : 0 );
    state.fieldSeeds.clear();
    for( int i = 0; i < m_fields.entries(); i++ )
        state.fieldSeeds.append( m_fields( i ) ? m_fields( i )->getSeed() : 0 );
    state.emitterIndex.clear();
    if( m_emitterindex_h.isValid() )
    {
        const GA_Size npts = gdp->getNumPoints();
        state.emitterIndex.setCapacity( npts );
        for( GA_Index i = 0; i < npts; i++ )
            state.emitterIndex.append( m_emitterindex_h.get( gdp->pointOffset( i ) ) );
    }
}

void
SOP_YAPS::restoreSimState (const SimState &state)
{
    m_particleIndexIt = state.nextId;
    m_seed = state.seed;
    for( int i = 0; i < m_emitters.entries() && i < state.emitterSrcPt.entries(); i++ )
        if( m_emitters( i ) )
            m_emitters( i )->sourceptnum = state.emitterSrcPt( i );
    for( int i = 0; i < m_colliders.entries() && i < state.colliderSeeds.entries(); i++ )
        if( m_colliders( i ) )
            m_colliders( i )->setSeed( state.colliderSeeds( i ) );
    for( int i = 0; i < m_fields.entries() && i < state.fieldSeeds.entries(); i++ )
        if( m_fields( i ) )
            m_fields( i )->setSeed( state.fieldSeeds( i ) );
}

bool
SOP_YAPS::restoreFromCache (int frame, UT_String &why)
{
    const GU_Detail *cached = m_cache.detail( frame );
    const SimState  *state = m_cache.state( frame );
    if( !cached || !state )
    {
        why.sprintf( "frame %d is not in the cache", frame );
        return false;
    }
    // gdp is the simulation detail during the cook
    gdp->duplicate( *cached );
    // duplicate() leaves out private attributes: rebuild "emitterindex"
    // from the values stored with the frame (point index order is kept)
    if( state->emitterIndex.entries() != gdp->getNumPoints() )
    {
        why.sprintf( "frame %d has %d emitter indices for %d points", frame,
                int( state->emitterIndex.entries() ), int( gdp->getNumPoints() ) );
        return false;
    }
    GA_RWHandleI emitterindex( gdp->addIntTuple( GA_ATTRIB_POINT, GA_SCOPE_PRIVATE, "emitterindex",
                1, GA_Defaults( 0 ), 0, 0, GA_STORE_INT8 ) );
    if( emitterindex.isValid() )
        for( GA_Index i = 0; i < gdp->getNumPoints(); i++ )
            emitterindex.set( gdp->pointOffset( i ), state->emitterIndex( i ) );
    if( !rebindSimDetail( why ) )
        return false;
    restoreSimState( *state );
    m_lastCookTime = chman->getTime( frame );
    return true;
}

int
SOP_YAPS::clearCacheCallback (void *data, int index, fpreal32 time, const PRM_Template *tplate)
{
    SOP_YAPS *sop = (SOP_YAPS *)data;
    if( !sop )
        return 0;
    sop->m_cache.reset();
    sop->updateCacheComment();
    sop->forceRecook();
    return 1;
}

namespace {
/// Dependency micro-node for the simulation's sources. Houdini's dependency
/// graph calls becameDirty() when the data of one of its inputs is dirtied by
/// an edit somewhere upstream (a parameter, a connection); that's how DOPs
/// know to invalidate their cache.
class yaps_SourcesMicroNode : public DEP_MicroNode
{
public:
    explicit yaps_SourcesMicroNode( SOP_YAPS &sop ) : mySop( sop ) {}
    const char *className() const override { return "yaps_SourcesMicroNode"; }
    void becameDirty( DEP_MicroNode &src, const DEP_PropagateData &propdata ) override
    {
        mySop.sourcesModified( src );
        DEP_MicroNode::becameDirty( src, propdata );
    }
private:
    SOP_YAPS &mySop;
};
}

void
SOP_YAPS::sourcesModified (const DEP_MicroNode &src)
{
    if( m_debug_prm > 1 )
        std::cout << "YAPS: source dirtied (" << src.className() << ")" << std::endl;
    m_inputsmodified = true;
}

void
SOP_YAPS::registerSources ()
{
    if( !m_inputsmicronode )
        m_inputsmicronode.reset( new yaps_SourcesMicroNode( *this ) );
    m_inputsmicronode->clearInputs();
    auto add = [&]( OP_Node *node )
    {
        if( node && node != this )
            m_inputsmicronode->addExplicitInput( node->dataMicroNode() );
    };
    for( int i = 0; i < nConnectedInputs(); i++ )
        add( getInput( i ) );
    for( int i = 0; i < m_emitters.entries(); i++ )
        if( m_emitters( i ) )
            add( m_emitters( i )->sopnode );
    for( int i = 0; i < m_colliders.entries(); i++ )
        if( m_colliders( i ) )
            add( m_colliders( i )->getSOPNode() );
    for( int i = 0; i < m_fields.entries(); i++ )
        if( m_fields( i ) )
            add( m_fields( i )->getSOPNode() );
    if( m_useterrain_prm )
        add( m_terrain.sopnode );
}

void
SOP_YAPS::updateCacheComment ()
{
    static const std::string prefix( "YAPS cache: " );

    // Our line, if any
    std::string line;
    if( m_cachecomment_prm )
    {
        char buf[256];
        if( !m_cachesim_prm )
            snprintf( buf, sizeof( buf ), "%soff", prefix.c_str() );
        else if( m_cache.isEmpty() )
            snprintf( buf, sizeof( buf ), "%sempty", prefix.c_str() );
        else
            snprintf( buf, sizeof( buf ), "%sframes %d-%d (%d frames, %.1f MB)", prefix.c_str(),
                    m_cache.firstFrame(), m_cache.lastFrame(), m_cache.numFrames(),
                    double( m_cache.memoryUsage() ) / ( 1024.0 * 1024.0 ) );
        line = buf;
    }

    // Keep the user's lines, replace ours
    // auto&& keeps getComment()'s result alive whether it returns a reference or a value
    const std::string current = [this]() {
        auto &&comment = getComment();
        const char *c = comment.c_str();
        return std::string( c ? c : "" );
    }();
    std::string updated;
    size_t pos = 0;
    while( pos <= current.size() && !current.empty() )
    {
        size_t nl = current.find( '\n', pos );
        std::string l = current.substr( pos, nl == std::string::npos ? std::string::npos : nl - pos );
        if( l.compare( 0, prefix.size(), prefix ) != 0 && !l.empty() )
        {
            if( !updated.empty() )
                updated += '\n';
            updated += l;
        }
        if( nl == std::string::npos )
            break;
        pos = nl + 1;
    }
    if( !line.empty() )
    {
        if( !updated.empty() )
            updated += '\n';
        updated += line;
    }
    if( updated != current )
        setComment( updated.c_str() );
}

void
SOP_YAPS::getNodeSpecificInfoText (OP_Context &context, OP_NodeInfoParms &iparms)
{
    SOP_Node::getNodeSpecificInfoText( context, iparms );
    UT_WorkBuffer buf;
    if( !m_cachesim_prm )
        buf.sprintf( "YAPS cache: off\n" );
    else if( m_cache.isEmpty() )
        buf.sprintf( "YAPS cache: empty\n" );
    else
        buf.sprintf( "YAPS cache: frames %d-%d (%d frames, %.1f MB)\n",
                m_cache.firstFrame(), m_cache.lastFrame(), m_cache.numFrames(),
                double( m_cache.memoryUsage() ) / ( 1024.0 * 1024.0 ) );
    iparms.append( buf.buffer() );
}

bool
SOP_YAPS::isResetParmDirty (const char *name, int inst, double now)
{
    std::string parmname(name);
    const size_t hash = parmname.find('#');
    if( hash != std::string::npos )
        parmname.replace(hash, 1, std::to_string(inst));
    if( !hasParm(parmname.c_str()) )
        return false;
    // An animated parameter (e.g. birth rate "$FF == 1") changes every frame
    // by design; treating that as an edit reset the simulation on every frame.
    if( isParmTimeDependent(parmname.c_str()) )
        return false;
    return isParmDirty(parmname.c_str(), now);
}

ResetFlags
SOP_YAPS::updateParametersValues (double now)
{
    ResetFlags flags;
    // Look for parameters that forces a whole system reset
    //std::cout << "Entries in reset parms: " <<  resetSystemParms.entries()<< std::endl;
    for (int i = 0; i < resetSystemParmsNames.entries(); i++) {
        //std::cout << "Check reset param: " <<  resetSystemParmsNames(i).buffer() << std::endl;
        if(isResetParmDirty(resetSystemParmsNames(i).buffer(), 0, now)) {
            flags.system = true;
            //std::cout << "Parameter " << resetSystemParmsNames(i).buffer() << " forces reset" << std::endl;
            //break;
        }
    }
    //for(int nemitter = 0; nemitter < m_emitters.entries(); nemitter++) {
    for(int nemitter = 0; nemitter < evalInt("emitters", 0, 0); nemitter++) {
        for (int i = 0; i < resetSystemEmittersParmsNames.entries(); i++) {
            int ninst = nemitter + 1;
            //std::cout << "Check reset param: " <<  resetSystemEmittersParmsNames(i).buffer() << ", Instance: " << ninst << std::endl;
            if(isResetParmDirty(resetSystemEmittersParmsNames(i).buffer(), ninst, now)) {
                flags.system = true;
                //std::cout << "Parameter " << resetSystemEmittersParmsNames(i).buffer() << " forces reset" << std::endl;
                //break;
            }
        }
    }
    //std::cout << "Numbers of colliders: " << m_colliders.entries() << std::endl;
    //for(int ncollider = 0; ncollider < m_colliders.entries(); ncollider++) {
    for(int ncollider = 0; ncollider < evalInt("colliders", 0, 0); ncollider++) {
        for (int i = 0; i < resetSystemCollidersParmsNames.entries(); i++) {
            int ninst = ncollider + 1;
            //std::cout << "Check reset param: " << resetSystemCollidersParmsNames(i).buffer() << ", Instance: " << ninst << std::endl;
            if(isResetParmDirty(resetSystemCollidersParmsNames(i).buffer(), ninst, now)) {
                flags.system = true;
                //std::cout << "Parameter " << resetSystemCollidersParmsNames(i).buffer() << " forces reset" << std::endl;
                //break;
            }
        }
    }
    //for(int nfield = 0; nfield < m_fields.entries(); nfield++) {
    for(int nfield = 0; nfield < evalInt("fields", 0, 0); nfield++) {
        for (int i = 0; i < resetSystemFieldsParmsNames.entries(); i++) {
            int ninst = nfield + 1;
            //std::cout << "Check reset param: " <<
            //resetSystemFieldsParmsNames(i).buffer() << ", Instance: " << ninst << std::endl;
            if(isResetParmDirty(resetSystemFieldsParmsNames(i).buffer(), ninst, now)) {
                flags.system = true;
                //std::cout << "Parameter " << resetSystemFieldsParmsNames(i).buffer() << " forces reset" << std::endl;
                //break;
            }
        }
    }

    // Look for parameters that forces a visualization reset
    for (int i = 0; i < resetVisualizationParmsNames.entries(); i++) {
        if(isParmDirty(resetVisualizationParmsNames(i).buffer(), now)) {
            //std::cout << "Parameter " << resetVisualizationParmsNames(i).buffer() << " forces visualization reset" << std::endl;
            flags.visualization = true;
            //break;
        }
    }

    // Get parameters values:
    //GROUP(m_sourceGrpName_prm);
    // Top layer
        m_start_prm        = evalInt("start", 0, 0);
    // Emitter
        m_nemitters_prm  = evalInt("emitters", 0, 0);
        m_enableemitter_prm.clear(); m_enableemitter_prm.bumpSize(m_nemitters_prm);
        m_emituseinput_prm.clear(); m_emituseinput_prm.bumpSize(m_nemitters_prm);
        m_emittype_prm.clear(); m_emittype_prm.bumpSize(m_nemitters_prm);
        m_birth_prm.clear(); m_birth_prm.bumpSize(m_nemitters_prm);
        m_emitrandom_prm.clear(); m_emitrandom_prm.bumpSize(m_nemitters_prm);
        m_life_prm.clear(); m_life_prm.bumpSize(m_nemitters_prm);
        m_lifevar_prm.clear(); m_lifevar_prm.bumpSize(m_nemitters_prm);
        m_inheritvel_prm.clear(); m_inheritvel_prm.bumpSize(m_nemitters_prm);
        m_bounciness_prm.clear(); m_bounciness_prm.bumpSize(m_nemitters_prm);
        m_friction_prm.clear(); m_friction_prm.bumpSize(m_nemitters_prm);
        m_vel_prm.clear(); m_vel_prm.bumpSize(m_nemitters_prm);
        m_var_prm.clear(); m_var_prm.bumpSize(m_nemitters_prm);
        m_emitsoppath_prm.clear(); m_emitsoppath_prm.bumpSize(m_nemitters_prm);
        m_emitattr_prm.clear(); m_emitattr_prm.bumpSize(m_nemitters_prm);
        m_inheritattribs_prm.clear(); m_inheritattribs_prm.bumpSize(m_nemitters_prm);
        m_inheritgroups_prm.clear(); m_inheritgroups_prm.bumpSize(m_nemitters_prm);
        m_accurateemit_prm.clear(); m_accurateemit_prm.bumpSize(m_nemitters_prm);
        for(int i = 1; i <= m_nemitters_prm; i++)
        {
            m_enableemitter_prm.insert(evalIntInst("enableemitter_#", &i, 0, now), i-1);
            m_emituseinput_prm.insert(evalIntInst("emituseinput_#", &i, 0, 0), i-1);
            m_emittype_prm.insert(evalIntInst("emittype_#", &i, 0, 0), i-1);
            m_birth_prm.insert(evalIntInst("birth_#", &i, 0, now), i-1);
            m_emitrandom_prm.insert(evalIntInst("emitrandom_#", &i, 0, 0), i-1);
            m_life_prm.insert(evalFloatInst("life_#", &i, 0, now), i-1);
            m_lifevar_prm.insert(evalFloatInst("lifevar_#", &i, 0, now), i-1);
            m_inheritvel_prm.insert(evalFloatInst("inheritvel_#", &i, 0, now), i-1);
            m_bounciness_prm.insert(evalFloatInst("bounciness_#", &i, 0, now), i-1);
            m_friction_prm.insert(evalFloatInst("friction_#", &i, 0, now), i-1);
            m_vel_prm.insert(UT_Vector3(
                        evalFloatInst("vel_#", &i, 0, now),
                        evalFloatInst("vel_#", &i, 1, now),
                        evalFloatInst("vel_#", &i, 2, now)
                        ), i-1);
            m_var_prm.insert(UT_Vector3(
                        evalFloatInst("var_#", &i, 0, now),
                        evalFloatInst("var_#", &i, 1, now),
                        evalFloatInst("var_#", &i, 2, now)
                        ), i-1);
            m_accurateemit_prm.insert(evalIntInst("accurateemit_#", &i, 0, 0), i-1);
            evalStringInst("emitsoppath_#", &i, m_emitsoppath_prm(i-1), 0, 0);
            evalStringInst("emitattr_#", &i, m_emitattr_prm(i-1), 0, 0);
            evalStringInst("inheritattribs_#", &i, m_inheritattribs_prm(i-1), 0, 0);
            evalStringInst("inheritgroups_#", &i, m_inheritgroups_prm(i-1), 0, 0);
        }

    // Colliders
        m_ncolliders_prm  = evalInt("colliders", 0, 0);
        m_enablecollider_prm.clear(); m_enablecollider_prm.bumpSize(m_ncolliders_prm);
        m_collideruseinput_prm.clear(); m_collideruseinput_prm.bumpSize(m_ncolliders_prm);
        m_collisiontype_prm.clear(); m_collisiontype_prm.bumpSize(m_ncolliders_prm);
        m_collisionbehaviour_prm.clear(); m_collisionbehaviour_prm.bumpSize(m_ncolliders_prm);
        m_collidersoppath_prm.clear(); m_collidersoppath_prm.bumpSize(m_ncolliders_prm);
        m_collisiongrp_prm.clear(); m_collisiongrp_prm.bumpSize(m_ncolliders_prm);
        m_collisionvelgrp_prm.clear(); m_collisionvelgrp_prm.bumpSize(m_ncolliders_prm);
        m_collisionthreshold_prm.clear(); m_collisionthreshold_prm.bumpSize(m_ncolliders_prm);
        m_collisionoffset_prm.clear(); m_collisionoffset_prm.bumpSize(m_ncolliders_prm);
        m_collisionroughness_prm.clear(); m_collisionroughness_prm.bumpSize(m_ncolliders_prm);
        m_collisionbounciness_prm.clear(); m_collisionbounciness_prm.bumpSize(m_ncolliders_prm);
        m_collisionfriction_prm.clear(); m_collisionfriction_prm.bumpSize(m_ncolliders_prm);
        m_scalecolvel_prm.clear(); m_scalecolvel_prm.bumpSize(m_ncolliders_prm);
        m_invertcollider_prm.clear(); m_invertcollider_prm.bumpSize(m_ncolliders_prm);
        m_accuratecollider_prm.clear(); m_accuratecollider_prm.bumpSize(m_ncolliders_prm);
        for(int i = 1; i <= m_ncolliders_prm; i++)
        {
            m_enablecollider_prm.insert(evalIntInst("enablecollider_#", &i, 0, now), i-1);
            m_collideruseinput_prm.insert(evalIntInst("collideruseinput_#", &i, 0, 0), i-1);
            evalStringInst("collidersoppath_#", &i, m_collidersoppath_prm(i-1), 0, 0);
            evalStringInst("collisiongrp_#", &i, m_collisiongrp_prm(i-1), 0, 0);
            evalStringInst("collisionvelgrp_#", &i, m_collisionvelgrp_prm(i-1), 0, 0);
            m_collisiontype_prm.insert(evalIntInst("collisiontype_#", &i, 0, 0), i-1);
            m_collisionbehaviour_prm.insert(evalIntInst("collisionbehaviour_#", &i, 0, 0), i-1);
            m_collisionthreshold_prm.insert(evalFloatInst("collisionthreshold_#", &i, 0, now), i-1);
            m_collisionoffset_prm.insert(evalFloatInst("collisionoffset_#", &i, 0, now), i-1);
            m_collisionroughness_prm.insert(evalFloatInst("collisionroughness_#", &i, 0, now), i-1);
            m_collisionbounciness_prm.insert(evalFloatInst("collisionbounciness_#", &i, 0, now), i-1);
            m_collisionfriction_prm.insert(evalFloatInst("collisionfriction_#", &i, 0, now), i-1);
            m_scalecolvel_prm.insert(evalFloatInst("scalecolvel_#", &i, 0, now), i-1);
            m_invertcollider_prm.insert(evalIntInst("invertcollider_#", &i, 0, 0), i-1);
            m_accuratecollider_prm.insert(evalIntInst("accuratecollider_#", &i, 0, 0), i-1);
        }
    // Fields
        m_nfields_prm  = evalInt("fields", 0, 0);
        m_enablefield_prm.clear(); m_enablefield_prm.bumpSize(m_nfields_prm);
        m_fielduseinput_prm.clear(); m_fielduseinput_prm.bumpSize(m_nfields_prm);
        m_fieldtype_prm.clear(); m_fieldtype_prm.bumpSize(m_nfields_prm);
        m_fieldbehaviour_prm.clear(); m_fieldbehaviour_prm.bumpSize(m_nfields_prm);
        m_fieldsoppath_prm.clear(); m_fieldsoppath_prm.bumpSize(m_nfields_prm);
        m_fieldgrp_prm.clear(); m_fieldgrp_prm.bumpSize(m_nfields_prm);
        m_scalefield_prm.clear(); m_scalefield_prm.bumpSize(m_nfields_prm);
        m_fielddir_prm.clear(); m_fielddir_prm.bumpSize(m_nfields_prm);
        m_scalefield_prm.clear(); m_scalefield_prm.bumpSize(m_nfields_prm);
        m_fieldadvecttype_prm.clear(); m_fieldadvecttype_prm.bumpSize(m_nfields_prm);
        m_fieldapply_prm.clear(); m_fieldapply_prm.bumpSize(m_nfields_prm);
        m_fielddistscale_prm.clear(); m_fielddistscale_prm.bumpSize(m_nfields_prm);
        m_fieldmaxdist_prm.clear(); m_fieldmaxdist_prm.bumpSize(m_nfields_prm);
        m_fielddistscaleramp_prm.clear(); m_fielddistscaleramp_prm.bumpSize(m_nfields_prm);
        m_invertfield_prm.clear(); m_invertfield_prm.bumpSize(m_nfields_prm);
        m_accuratefield_prm.clear(); m_accuratefield_prm.bumpSize(m_nfields_prm);
        for(int i = 1; i <= m_nfields_prm; i++)
        {
            m_enablefield_prm.insert(evalIntInst("enablefield_#", &i, 0, now), i-1);
            m_fielduseinput_prm.insert(evalIntInst("fielduseinput_#", &i, 0, 0), i-1);
            evalStringInst("fieldsoppath_#", &i, m_fieldsoppath_prm(i-1) , 0, 0);
            evalStringInst("fieldgrp_#", &i, m_fieldgrp_prm(i-1) , 0, 0);
            m_fieldtype_prm.insert(evalIntInst("fieldtype_#", &i, 0, 0), i-1);
            m_fieldbehaviour_prm.insert(evalIntInst("fieldbehaviour_#", &i, 0, 0), i-1);
            m_scalefield_prm.insert(evalFloatInst("scalefield_#", &i, 0, now), i-1);
            m_fielddir_prm.insert(UT_Vector3(
                        evalFloatInst("fielddir_#", &i, 0, now),
                        evalFloatInst("fielddir_#", &i, 1, now),
                        evalFloatInst("fielddir_#", &i, 2, now)
                        ), i-1);
            m_fieldadvecttype_prm.insert(evalIntInst("fieldadvecttype_#", &i, 0, 0), i-1);
            m_fieldapply_prm.insert(evalFloatInst("fieldapply_#", &i, 0, 0), i-1);
            m_fielddistscale_prm.insert(evalFloatInst("fielddistscale_#", &i, 0, 0), i-1);
            m_fieldmaxdist_prm.insert(evalFloatInst("fieldmaxdist_#", &i, 0, now), i-1);
            // FIXME: Cant get ramp in multiaprm block working so far.
            //updateRampFromMultiParm(now, getParm("fielddistscaleramp_#"), m_fielddistscaleramp_prm(i-1));
            //updateRampFromMultiParm(now, *getParmPtrInst("fielddistscaleramp_#", &i), m_fielddistscaleramp_prm(i-1));
            m_invertfield_prm.insert(evalIntInst("invertfield_#", &i, 0, 0), i-1);
            m_accuratefield_prm.insert(evalIntInst("accuratefield_#", &i, 0, 0), i-1);
        }
    // Simulation
        m_gravity_prm[0]        = evalFloat("gravity", 0, now);
        m_gravity_prm[1]        = evalFloat("gravity", 1, now);
        m_gravity_prm[2]        = evalFloat("gravity", 2, now);
        m_useground_prm         = evalInt("useground", 0, 0);
        m_groundheight_prm      = evalFloat("groundheight", 0, now);
        m_groundbehaviour_prm   = evalInt("groundbehaviour", 0, 0);
        m_groundroughness_prm   = evalFloat("groundroughness", 0, now);
        m_groundbounciness_prm  = evalFloat("groundbounciness", 0, now);
        m_groundfriction_prm    = 1 - evalFloat("groundfriction", 0, now);
        m_useterrain_prm        = evalInt("useterrain", 0, 0);
        m_terrainbehaviour_prm        = evalInt("terrainbehaviour", 0, 0);
        evalString( m_terrainsoppath_prm, "terrainsoppath", 0, 0);
        m_terrainroughness_prm  = evalFloat("terrainroughness", 0, now);
        m_terrainbounciness_prm = evalFloat("terrainbounciness", 0, now);
        m_terrainfriction_prm   = 1 - evalFloat("terrainfriction", 0, now);
        m_usedomain_prm         = evalInt("usedomain", 0, 0);
        m_domaincenter_prm[0]   = evalFloat("domaincenter", 0, now);
        m_domaincenter_prm[1]   = evalFloat("domaincenter", 1, now);
        m_domaincenter_prm[2]   = evalFloat("domaincenter", 2, now);
        m_domainrotate_prm[0]   = evalFloat("domainrotate", 0, now);
        m_domainrotate_prm[1]   = evalFloat("domainrotate", 1, now);
        m_domainrotate_prm[2]   = evalFloat("domainrotate", 2, now);
        m_domainsize_prm[0]     = evalFloat("domainsize", 0, now);
        m_domainsize_prm[1]     = evalFloat("domainsize", 1, now);
        m_domainsize_prm[2]     = evalFloat("domainsize", 2, now);
        m_domainx_prm           = evalInt("domainx", 0, 0);
        m_domainnegx_prm        = evalInt("domainnegx", 0, 0);
        m_domainy_prm           = evalInt("domainy", 0, 0);
        m_domainnegy_prm        = evalInt("domainnegy", 0, 0);
        m_domainz_prm           = evalInt("domainz", 0, 0);
        m_domainnegz_prm        = evalInt("domainnegz", 0, 0);
        m_domainbehaviour_prm   = evalInt("domainbehaviour", 0, 0);
        m_domainroughness_prm   = evalFloat("domainroughness", 0, now);
        m_domainbounciness_prm  = evalFloat("domainbounciness", 0, now);
        m_domainfriction_prm    = 1 - evalFloat("domainfriction", 0, now);
    // Solver
        m_substeps_prm       = evalInt("substeps", 0, 0);
        m_seed_prm           = evalInt("seed", 0, now);
        m_ignoremass_prm     = evalInt("ignoremass", 0, 0);
        m_mass_prm           = evalFloat("mass", 0, now);
        m_ignoredrag_prm     = evalInt("ignoredrag", 0, 0);
        m_drag_prm           = evalFloat("drag", 0, now);
        m_maxparticles_prm   = evalInt("maxparticles", 0, 0);
        m_goalvel_prm        = evalFloat("goalvel", 0, now);
        m_createpartprim_prm = evalInt("createpartprim", 0, 0);
        m_nomulti_prm        = evalInt("nomulti", 0, 0);
        m_debug_prm          = evalInt("debug", 0, 0);
        m_outputoutliner_prm = evalInt("outputoutliner", 0, 0);
        m_showoutliner_prm   = evalInt("showoutliner", 0, 0);
        m_outputprofile_prm  = evalInt("outputprofile", 0, 0);
        m_cachesim_prm       = evalInt("cachesim", 0, 0);
        m_cachemaxframes_prm = evalInt("cachemaxframes", 0, 0);
        m_cachemaxmem_prm    = evalInt("cachemaxmem", 0, 0);
        m_cachecomment_prm   = evalInt("cachecomment", 0, 0);
        if( m_cachesim_prm )
            m_cache.setLimits( m_cachemaxframes_prm, exint( m_cachemaxmem_prm ) * 1024 * 1024 );
        else
            m_cache.reset();
    // Attributes
        m_stateattrs_prm            = evalInt("stateattrs", 0, 0);
        m_collisionattrs_prm        = evalInt("collisionattrs", 0, 0);
        m_collisionattrspersist_prm = evalInt("collisionattrspersist", 0, 0);
        m_speed_prm                 = evalInt("speed", 0, 0);
        // Groups
            m_justborngrp_prm  = evalInt("justborngrp", 0, 0);
            m_emittersgrp_prm  = evalInt("emittersgrp", 0, 0);
            evalString(m_emittersgrpprefix_prm, "emittersgrpprefix", 0, 0);
        // CVEX
    // Visualization
        m_enableguides_prm        = evalInt("enableguides", 0, 0);
        m_groundsize_prm          = evalInt("groundsize", 0, 0);
        m_grounddiv_prm           = evalInt("grounddiv", 0, 0);
        m_domaindiv_prm           = evalInt("domaindiv", 0, 0);
        m_enableprevclr_prm       = evalInt("enableprevclr", 0, 0);
        m_prevclrattr_prm         = evalInt("prevclrattr", 0, 0);
        m_prevclrattrremapmin_prm = evalFloat("prevclrattrremap", 0, now);
        m_prevclrattrremapmax_prm = evalFloat("prevclrattrremap", 1, now);
        m_prevclrramppresets_prm  = evalInt("prevclrramppresets", 0, 0);
        evalString(m_prevclrcustomattr_prm, "prevclrcustomattr", 0, 0);
        updateRampFromMultiParm(now, getParm("prevclrramp"), m_prevclrramp_prm);

    return flags;
}
        
bool 
SOP_YAPS::isGdpCorrectlyInitialised ()
{
    //GA_Stat stats;
    //gdp->stat(stats);
    //if(!stats.getPrimitiveCount())
        //return false;
    //if(!stats.getPrimitiveTypeCount("Part"))
        //return false;
    //if(gdp->pointAttribs().entries() < 6)
        //return false;
    //if(m_id_h.isInvalid())
        //return false;
    //if(m_v_h.isInvalid())
        //return false;
    //if(m_life_h.isInvalid())
        //return false;
    //if(m_age_h.isInvalid())
        //return false;
    //if(m_state_h.isInvalid())
        //return false;

    
    return true;
}


void 
SOP_YAPS::updateParticleProperties (ParticleProperties &properties, const GA_Offset ptOffset)
{
    properties.id    = m_id_h.get(ptOffset);
    properties.age   = m_age_h.get(ptOffset) + m_tinc;
    properties.life  = m_life_h.get(ptOffset);
    properties.vel   = m_v_h.get(ptOffset);
    properties.pos   = properties.initpos = gdp->getPos3(ptOffset);
    properties.state = m_state_h.get(ptOffset);;
    // Optional attributes that can exists in the particles and affect the
    // solver
    if(!m_ignoremass_prm) //Mass
    {
        properties.mass = m_mass_prm;
        if(m_mass_h.isValid())
            properties.mass *= m_mass_h.get(ptOffset);
        properties.mass = SYSmax(properties.mass, 1e-4); // Ensure mass is never zero
    }
    else
        properties.mass = 1;
    if(!m_ignoredrag_prm) // Drag
    {
        properties.drag = m_drag_prm;
        if(m_drag_h.isValid())
            properties.drag *= m_drag_h.get(ptOffset);
    }
    else
        properties.drag = 0;
    if(m_bounciness_h.isValid()) // Bounciness
        properties.bounciness = m_bounciness_h.get(ptOffset);
    else
        properties.bounciness = m_bounciness_prm( m_emitterindex_h.get( ptOffset ) );

    if(m_friction_h.isValid()) // Friction
        properties.friction = m_friction_h.get(ptOffset);
    else
        properties.friction = m_friction_prm( m_emitterindex_h.get( ptOffset ) );
}

void 
SOP_YAPS::updateParticleAttributes (ParticleProperties &properties, 
        const GA_Offset ptOffset, const UT_JobInfo *info)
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
            //std::cout << "Particle is just born" << std::endl;
            //m_born_h.set(ptOffset, 1);
        //}
        //else
            //m_born_h.set(ptOffset, 0);

        m_born_h.set(ptOffset, int((properties.state & BIRTH) == BIRTH));
        //m_born_h.set(ptOffset, (properties.state & BIRTH) == BIRTH ? 1 : 0);
        m_dead_h.set(ptOffset, int((properties.state & DEATH) == DEATH));
        m_stuck_h.set(ptOffset, int((properties.state & STUCK) == STUCK));
        // collision state is update if not persistant in subframes is needed,
        // or if between frames still there is no collision
        if( !m_collisionattrspersist_prm || ( m_sample > 0 && !m_collided_h.get(ptOffset )) )
            m_collided_h.set(ptOffset, int((properties.state & COLLIDED) == COLLIDED)); 
        m_split_h.set(ptOffset, int((properties.state & SPLIT) == SPLIT));
    }
    // Collision
    if(m_collisionattrs_prm)
    {
        if(!m_stateattrs_prm) {
            if( !m_collisionattrspersist_prm || ( m_sample > 0 && !m_collided_h.get(ptOffset )) )
                m_collided_h.set(ptOffset, int((properties.state & COLLIDED) == COLLIDED));
        }
        //int hascollided = m_hascollided_h.get(ptOffset);
        if(!m_hascollided_h.get(ptOffset) && (properties.state & COLLIDED) == COLLIDED) {
            m_hascollided_h.set(ptOffset, 1);
        }
        // Only update collision data in the moment the collision happens:
        if( (properties.state & COLLIDED) == COLLIDED) {
            m_colN_h.set(ptOffset, properties.colN);
            m_colP_h.set(ptOffset, properties.colP);
            m_colUVW_h.set(ptOffset, properties.colUVW);
        }

    }
    // FIXME: finish persistent collider state. 
    // Correct collision state to make it persistent between subframes for the
    // rest of the simulation step
    // m_collided_h only exists when State or Collision attributes are on;
    // without this check substeps > 1 dereferenced an unbound handle (crash).
    if( m_collisionattrspersist_prm && m_sample > 0 && m_collided_h.isValid() && m_collided_h.get(ptOffset) )
        properties.state |= COLLIDED; // Set

    // Misc
    if(m_speed_prm)
        m_speed_h.set(ptOffset, properties.vel.length());
    if(m_enableprevclr_prm)
    {
        setParticlePrevClr(ptOffset, properties);
    }
}


bool
SOP_YAPS::solveGroundCollision (ParticleProperties &properties, const float groundHeight)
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
                YAPSUtils::solveCollisionVel(properties, m_groundN, m_groundbounciness_prm, 
                        m_groundfriction_prm, m_seed, m_goalvel_prm, m_groundroughness_prm);
                properties.pos(1) = groundHeight;
                properties.colP = properties.pos;
                break;
            case STICK:
                // Update pos, stop particle
                properties.pos(1) = groundHeight;
                properties.colP = properties.pos;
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
SOP_YAPS::solveTerrainCollision (ParticleProperties &properties)
{
    if(m_terrainbehaviour_prm == NOCOLLISION || m_terrainbehaviour_prm == SPLIT)
        return false;

    // Detect collision
    // With terrains, detectTerrainCollision(  ... ) modifies pos and N when
    // collision is detected
    if( detectTerrainCollision( properties ) ) {
        // Do behaviour
        switch (m_terrainbehaviour_prm) {
            case PASSTHROUGH:
                break;
            case KILL:
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                break;
            case BOUNCE:
                // Update vel and pos
                YAPSUtils::solveCollisionVel(properties, properties.colN, m_terrainbounciness_prm, 
                        m_terrainfriction_prm, m_seed, m_goalvel_prm, m_terrainroughness_prm);
                break;
            case STICK:
                // Update pos, stop particle
                // Pos is already updated in detectTerrainCollision()
                properties.vel.assign(0, 0, 0);
                properties.state |= STUCK;
                properties.state &= ~MOVING;
                break;
        }
        return true;
    }
    return false;
}

bool
SOP_YAPS::detectTerrainCollision ( ParticleProperties &properties )
{
    float sampleval;
    // First check particle is inside heightfield bbox
    if( properties.pos.y() > m_terrain.bbox[3] || properties.pos.x() < m_terrain.bbox[0] || properties.pos.x() > m_terrain.bbox[1] || properties.pos.z() < m_terrain.bbox[4] || properties.pos.z() > m_terrain.bbox[5])

    {
        //std::cout << "Outside terrain bbox" << std::endl;
        return false;
    }
    //Get volume prim and sample heighfield
    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_terrain.prim;
    sampleval = vol->getValue( properties.pos );
    //std::cout << "Height at pos " << properties.pos << " : " << sampleval << std::endl;
    // Collision happened if particle's pos.y < sampleval
    if ( sampleval >= properties.pos.y( ) ) {
        // Pos. Collision point
        properties.pos[1] = sampleval;
        properties.colP = properties.pos;
        // Collision UVW
        properties.colUVW = (properties.pos - m_terrain.pos ) * m_terrain.xform;
        properties.colUVW += 1;
        properties.colUVW *= 0.5;
        // Collision normal
        vol->evaluateNormalVector( properties.colN, properties.colUVW.x(), properties.colUVW.y(), properties.colUVW.z() );

        return true;
    }
    else
        return false;

    return false;
}


bool 
SOP_YAPS::solveDomainCollision (ParticleProperties &properties)
{
    if(m_domainbehaviour_prm == NOCOLLISION || m_domainbehaviour_prm == SPLIT)
        return false;
    
    // Detect collision
    UT_Vector3 inDomainPos(properties.pos * m_domainNoScaleInverseXform);
    //UT_Vector3 inDomainVel(properties.pos * m_domainOnlyRotInverseXform);
    UT_Vector3 colN(0.0, 0.0, 0.0);
    bool collided = false;
    // X
    if(m_domainnegx_prm && inDomainPos(0) < -(m_domainsize_prm[0] * 0.5))
    {
        //std::cout << "X col" << std::endl;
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
                YAPSUtils::solveCollisionVel(properties, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_seed, m_goalvel_prm, m_domainroughness_prm);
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
        //std::cout << "-X col" << std::endl;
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
                YAPSUtils::solveCollisionVel(properties, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_seed, m_goalvel_prm, m_domainroughness_prm);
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
        //std::cout << "Y col" << std::endl;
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
                YAPSUtils::solveCollisionVel(properties, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_seed, m_goalvel_prm, m_domainroughness_prm);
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
        //std::cout << "-Y col" << std::endl;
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
                YAPSUtils::solveCollisionVel(properties, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_seed, m_goalvel_prm, m_domainroughness_prm);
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
        //std::cout << "Z col" << std::endl;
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
                YAPSUtils::solveCollisionVel(properties, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_seed, m_goalvel_prm, m_domainroughness_prm);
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
        //std::cout << "-Z col" << std::endl;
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
                YAPSUtils::solveCollisionVel(properties, colN, m_domainbounciness_prm, 
                        m_domainfriction_prm, m_seed, m_goalvel_prm, m_domainroughness_prm);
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


bool
SOP_YAPS::addEmitters(OP_Context &context)
{
    UT_String msg, err;
    if(m_debug_prm > 1)
        std::cout << "Adding emitters ..." << std::endl;
    // Clear emitters list
    if( !m_emitters.isEmpty( ) )
    {
        for( int i = 0; i < m_emitters.entries(); i++ )
            delete m_emitters(i);
    }
    m_emitters.clear();
    m_emitters.setCapacity(m_nemitters_prm);
    m_emittersgrps.clear();
    m_emittersgrps.setCapacity(m_nemitters_prm);
    // Outliner
    UT_String buf;
    m_outliner += "\n- Emitters:\n";

    for (int i = 0; i < m_nemitters_prm; i ++) {
        msg.sprintf("Emitter %d", i);
        err = msg;
        Emitter *emitter = new Emitter();
        OP_Node *tmp_node;

        // Init emitter
        emitter->enable = m_enableemitter_prm(i);
        //emitter.groups.clear();
        //emitter.srcgroups.clear();

        // Get source gdp
        if(m_emituseinput_prm(i)) {
            tmp_node = this->getInput(EMITTER);
            if(tmp_node) {
                UT_String path;
                tmp_node->getFullPath(path);
                emitter->sopnode = getSOPNode(path);
                err += " ,source from ";
                err += path;
                if (!emitter->sopnode) {
                    addError(SOP_ERR_INVALID_SRC, err.buffer());
                    return false;
                }

            }
            else {
                addError(SOP_ERR_INVALID_SRC, err.buffer());
                return false;
            }
            bool changed;
            useInputSource(EMITTER, changed, false);

        }
        else
        {
            emitter->sopnode = getSOPNode(m_emitsoppath_prm(i));
            if(!emitter->sopnode)
            {
                emitter->enable = false;
                m_emitters.insert(emitter, i);
                continue;
            }
            err += " ,source from ";
            err += m_emitsoppath_prm(i);
            addExtraInput(emitter->sopnode, OP_INTEREST_DATA); 
        }

        if(!emitter->enable)
        {
            emitter->enable = false;
            m_emitters.insert(emitter, i);
            continue;
        }

        //emitter->gdp = emitter->sopnode->getCookedGeo(context);
        emitter->gdp_hnd = emitter->sopnode->getCookedGeoHandle( context );
        if( emitter->gdp_hnd.isValid( ) )
        {
            emitter->gdp_hnd.addPreserveRequest();
            emitter->gdp = emitter->gdp_hnd.readLock();
        }
        if( !emitter->gdp_hnd.isValid( ) || !emitter->gdp )
        {
            if( emitter->gdp_hnd.isValid() )
            {
                emitter->gdp_hnd.unlock( emitter->gdp );
                emitter->gdp_hnd.removePreserveRequest();
                emitter->gdp_hnd = GU_ConstDetailHandle();
            }
            if(m_emituseinput_prm(i))
                addError(SOP_ERR_INVALID_SRC, err.buffer());
            else
                addError(SOP_ERR_BADNODE, err.buffer());

            return false;
        }

        // Add emitter groups if needed
        if(m_emittersgrp_prm)
        {
            UT_String name;
            name.sprintf("%s%d", m_emittersgrpprefix_prm.buffer(), i);
            m_emittersgrps.insert(gdp->createElementGroup(GA_ATTRIB_POINT, name.buffer()), i);
            if(!m_emittersgrps(i))
            {
                addError(SOP_ERR_INVALID_SRC, name.buffer());
                return false;
            }
        }

        // Emitter needs to be accurate
        emitter->accurateEmission = m_accurateemit_prm(i);

        // Is time dependent
        emitter->is_time_dependent = emitter->sopnode->isTimeDependent( context );


       // insert emitter
        m_emitters.insert(emitter, i);
        if(m_debug_prm > 2)
        {
            UT_String path;
            emitter->sopnode->getFullPath(path);
            std::cout << "\tAdding emitter " << i << ", from " << path << std::endl;
        }
        // Outliner
        buf.sprintf("%*c- %d:\n", 2, ' ', i);
        m_outliner += buf;
        UT_String path;
        emitter->sopnode->getFullPath(path);
        buf.sprintf("%*c- Source geometry from %s\n", 4, ' ', path.buffer());
        m_outliner += buf;
        if(!m_emittype_prm(i))
            buf.sprintf("%*c- Emit from points\n", 4, ' ');
        else
            buf.sprintf("%*c- Emit from all points\n", 4, ' ');
        m_outliner += buf;
        // Emit attribute
        //std::cout << "Emit attr: " << m_emitattr_prm(i).buffer() << std::endl;
        if( m_emitattr_prm(i).length() > 0 )
        {
            GA_ROAttributeRef emitattr_r =  emitter->gdp->findPointAttribute(m_emitattr_prm(i).buffer());
            if(emitattr_r.isValid() && emitattr_r.getTupleSize() == 1)
            {
                //buf.sprintf("%*cEmit from attribute: %s\n", 4, ' ', emitattr_r.getAttribute()->getName());
                buf.sprintf("%*c- Emit from attribute: %s\n", 4, ' ', emitattr_r.getAttribute()->getName().buffer());
            }
            else
                buf.sprintf("%*cEmit attribute %s not found or invalid\n", 4, ' ', m_emitattr_prm(i).buffer());
            m_outliner += buf;
        }

        if(!updateEmitter(i))
            return false;
    }

    return true;
}

bool
SOP_YAPS::updateEmitters( const uint sample, const OP_Context &start, const OP_Context *start_cur )
{
    if(m_debug_prm > 1)
        std::cout << "\t- Updating emitters ..." << std::endl;
    if( m_outputprofile_prm )
        m_timer.addTiming("Update emitters");

    for(int i = 0; i < m_emitters.entries(); i++)
    {
        if(!(m_emitters(i)->enable && m_enableemitter_prm(i)))
            continue;
        // Update emitter
        if( !updateEmitter( i, start, start_cur, sample  ) )
            return false;
    }

    if( m_outputprofile_prm )
        m_timer.stopTimer("Update emitters");

    return true;
}

bool
SOP_YAPS::updateEmitter(const uint index, const GU_Detail *emitterGdp)
{
    int indent = 4; // This is temporary

    if( m_debug_prm > 2 && emitterGdp )
        std::cout << "\t\t- Update emitter " << index << std::endl;

    if(emitterGdp != 0)
        m_emitters(index)->gdp = emitterGdp;

    // Whether or not to update attributes ref map or create it again
    if(m_emitters(index)->refmap.entries() > 0)
    {
        m_emitters(index)->refmap.replaceSource(*(m_emitters(index)->gdp), false);
    }
    else
    {
        // Create refmap
        // Create inherited attributes in particle system
        m_emitters(index)->refmap.bind(*gdp, *(m_emitters(index)->gdp));
        const GA_AttributeDict *dict = &(m_emitters(index)->gdp->pointAttribs());
        const GA_Attribute *atr;
        UT_String name;
        UT_String buf;
        UT_String buf2;

        buf.sprintf( "%*c- Inherit attributes: ", indent, ' ' );
        buf2.sprintf( "%*c- Attributes used by solver: ", indent, ' ' );

        for (GA_AttributeDict::iterator it = dict->begin(GA_SCOPE_PUBLIC);
                !it.atEnd(); ++it)
        {
            atr = it.attrib();
            name = atr->getName();
            if (name.multiMatch(m_inheritattribs_prm(index)) && (atr->getAIFTuple() || atr->getAIFStringTuple()))
            {
                GA_RWAttributeRef ref;
                if(!attrExistsInGdp(atr, gdp))
                {
                    ref = gdp->addPointAttrib(atr);
                    if(m_debug_prm > 2)
                        std::cout << "\t\t\t- Adding inherited attribute " << atr->getName() << std::endl;
                    buf += atr->getName();
                    buf += " ";
                    // Bind handlers for well known attributes
                    if(!strncmp(atr->getName(), "N", 1))
                    {
                        if(ref.isFloat() && ref.getTupleSize() == 3)
                        {
                            m_N_h.bind(ref.getAttribute());
                            //buf2 += "N ";
                        }
                    }
                    else if(!strncmp(atr->getName(), "mass", 4))
                    {
                        if(ref.isFloat() && ref.getTupleSize() == 1)
                        {
                            m_mass_h.bind(ref.getAttribute());
                            buf2 += "mass ";
                        }
                    }
                    else if(!strncmp(atr->getName(), "drag", 4))
                    {
                        if(ref.isFloat() && ref.getTupleSize() == 1)
                        {
                            m_drag_h.bind(ref.getAttribute());
                            buf2 += "drag ";
                        }
                    }
                    else if(!strncmp(atr->getName(), "bounciness", 10))
                    {
                        if(ref.isFloat() && ref.getTupleSize() == 1)
                        {
                            m_bounciness_h.bind(ref.getAttribute());
                            buf2 += "bounciness ";
                        }
                    }
                    else if(!strncmp(atr->getName(), "friction", 8))
                    {
                        if(ref.isFloat() && ref.getTupleSize() == 1)
                        {
                            m_bounciness_h.bind(ref.getAttribute());
                            buf2 += "friction ";
                        }
                    }
                    else {  }
                    // Check if created attribute is going to used for preview
                    if(!strcmp(atr->getName(), m_prevclrcustomattr_prm.buffer()))
                    {
                        if(ref.getStorageClass() == GA_STORECLASS_FLOAT &&
                                ref.getTupleSize() == 1)
                            m_prevattrf_h.bind(ref.getAttribute());
                        else if(ref.getStorageClass() == GA_STORECLASS_FLOAT &&
                                ref.getTupleSize() == 3)
                            m_prevattrv_h.bind(ref.getAttribute());
                    }
                }
                else
                {
                    // Cd is a special case. It can already exists if preview
                    // color is used. In that case bind to srcCd attribute
                    if(!strncmp(atr->getName(), "Cd", 2) && m_enableprevclr_prm)
                    {
                        UT_String srcCdName("srcCd");
                        if(m_srcclr_h.isInvalid())
                        {
                            m_srcclr_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, srcCdName.buffer(), 3, GA_Defaults(0.0), 0, 0, GA_STORE_REAL16));
                            if (m_srcclr_h.isValid())
                                m_srcclr_h.getAttribute()->setTypeInfo(GA_TYPE_COLOR);

                        }
                        ref = gdp->findPointAttribute( srcCdName.buffer());
                    }
                    else
                        ref = gdp->findPointAttrib(*atr);
                }
                if(ref.isValid())
                {
                    m_emitters(index)->refmap.append(ref.getAttribute(), atr);
                    // Check if there is velocity and normal attribute, needed
                    // of velocity initialisation
                    if(!strncmp(ref.getAttribute()->getName(), "v", 1) && ref.isFloat() && ref.getTupleSize() == 3)
                    {
                        m_emitters(index)->hasV = true;
                        buf2 += "v ";
                    }
                    if(!strncmp(ref.getAttribute()->getName(), "N", 1) && ref.isFloat() && ref.getTupleSize() == 3)
                    {
                        m_emitters(index)->hasN = true;
                        if( !m_emitters(index)->hasV )
                            buf2 += "N ";

                    }
                }
                else
                {
                    UT_String errorMsg( "Can't map inherited attribute ");
                    errorMsg += atr->getName();
                    addError(SOP_ERR_INVALID_ATTRIBUTE_NAME, errorMsg.buffer());
                    return false;
                }
            }
        }
        // Outliner
        buf +="\n";
        buf2 +="\n";
        if(m_reset)
        {
            m_outliner += buf;
            m_outliner += buf2;
        }
    }

    // Update special attributes needed from source but not necessarily
    // inherited
    // Emit attribute handlers
    if( m_emitattr_prm( index ).length() > 0 ) {
        GA_ROAttributeRef ref( m_emitters( index )->gdp->findPointAttribute( m_emitattr_prm( index ).buffer()) );
        //ref = m_emitters( index )->gdp->findPointAttribute( m_emitattr_prm( index ).buffer());
        if( ref.isValid() && ref.getTupleSize() == 1 ) {
            //std::cout << "Emitter attr: " <<  m_emitattr_prm( index ).buffer() << std::endl;
            m_emitters(index)->emitattrF_h.clear();
            m_emitters(index)->emitattrI_h.clear();
            if(ref.getStorageClass() == GA_STORECLASS_FLOAT)
                m_emitters(index)->emitattrF_h.bind( ref.getAttribute() );
            else if(ref.getStorageClass() == GA_STORECLASS_INT)
                m_emitters(index)->emitattrI_h.bind( ref.getAttribute() );
        }
        else {
            UT_String errorMsg( "Can't emit from attribute: ");
            errorMsg += m_emitattr_prm( index ).buffer();
            addError(SOP_ATTRIBUTE_INVALID, errorMsg.buffer());
            return false;
        }

    }

    // Update inherited groups
    GA_ElementGroup *ptgrp;
    m_emitters(index)->groups.clear();
    m_emitters(index)->srcgroups.clear();
    UT_String buf;
    buf.sprintf( "%*c- Inherit groups: ", indent, ' ' );
    GA_FOR_ALL_POINTGROUPS	(m_emitters(index)->gdp, ptgrp)
    {
        UT_String name(ptgrp->getName());
        if(name.multiMatch(m_inheritgroups_prm(index)))
        {
            uint grpIt = m_emitters(index)->groups.append();
            m_emitters(index)->groups(grpIt) = gdp->findPointGroup(name.buffer());
            if(!m_emitters(index)->groups(grpIt))
            {
                m_emitters(index)->groups(grpIt) = gdp->createElementGroup(GA_ATTRIB_POINT, name.buffer());
                if(!m_emitters(index)->groups(grpIt))
                {
                    UT_String errorMsg( "Cant map inherited point group ");
                    errorMsg += name;
                    addError(SOP_ERR_BAD_POINTGROUP, errorMsg.buffer());
                    return false;

                }
                buf += name;
                buf += " ";
            }
            m_emitters(index)->srcgroups.append(ptgrp);
        }
    }
    // Outliner
    buf +="\n";
    if(m_reset)
        m_outliner += buf;

    return true;
}

bool 
SOP_YAPS::updateEmitter (const uint index, const OP_Context &start, const OP_Context *start_cur,
        const uint sample)
{
    //int indent = 4; // This is temporary
    UT_String err;

    err.sprintf("Emitter %d", index);

    Emitter *emitter = m_emitters( index );

    // Only update emitter attributes handlers if geometry is new or is changing
    // along time
    if( emitter->is_time_dependent  && ( sample == 0 || emitter->accurateEmission  ) )
    {
        if(m_debug_prm > 2)
            std::cout << "\t\t- Update emitter " << index << std::endl;
        // Lock emitter handlers and get gdp.
        // This hasn't had an mpact in case emitter is not time dependent. Cooked
        // geo will be just the same and nde won't be recooked.
        // But locking geo allows to keep it consistent along the duration of the
        // solving step
        if( emitter->accurateEmission && start_cur )
            emitter->gdp_hnd = 
                //emitter->sopnode->getCookedGeoHandle( *( const_cast<OP_Context*>( start_cur ) ) );
                emitter->sopnode->getCookedGeoHandle( const_cast<OP_Context&>( *start_cur ) );
        else
            emitter->gdp_hnd = 
                emitter->sopnode->getCookedGeoHandle( const_cast<OP_Context&>( start ) );

        if( emitter->gdp_hnd.isValid( ) )
        {
            emitter->gdp_hnd.addPreserveRequest();
            emitter->gdp = emitter->gdp_hnd.readLock();
        }
        if( !emitter->gdp_hnd.isValid( ) || !emitter->gdp )
        {
            if( emitter->gdp_hnd.isValid() )
            {
                emitter->gdp_hnd.unlock( emitter->gdp );
                emitter->gdp_hnd.removePreserveRequest();
                emitter->gdp_hnd = GU_ConstDetailHandle();
            }
            if( m_emituseinput_prm( index ) )
                addError(SOP_ERR_INVALID_SRC, err.buffer());
            else
                addError(SOP_ERR_BADNODE, err.buffer());

            return error();
        }

        // Call generic updateEmitter
        return updateEmitter( index );
    }

    return true;
}

bool 
SOP_YAPS::releaseEmitters ( const unsigned sample, const bool force )
{
    for(int i = 0; i < m_emitters.entries(); i++)
    {
        // Don't release non time dependant emitter
        if( !m_emitters( i )->is_time_dependent && !force )
            continue;
        //std::cout << "Release Emitter " << i << std::endl;
        if( m_emitters( i )->gdp_hnd.isValid( ) )
        {
            if( m_emitters( i )->gdp_hnd.getPreserveRequest() )
                m_emitters( i )->gdp_hnd.removePreserveRequest();
            m_emitters( i )->gdp_hnd.unlock( m_emitters( i )->gdp );
            m_emitters( i )->gdp_hnd = GU_ConstDetailHandle();
            m_emitters( i )->gdp = 0;
        }
    }
    return true;
}


bool 
SOP_YAPS::attrExistsInGdp (const GA_Attribute *attr, const GU_Detail *targetGdp)
{
    GA_ROAttributeRef ref = targetGdp->findPointAttrib(*attr);
    if(ref.isValid())
    {
        if(ref.getStorageClass() == attr->getStorageClass() &&
                ref.getTupleSize() == attr->getTupleSize() &&
                ref.getTypeInfo() == attr->getTypeInfo())
            return true;
        else
            return false;
    }
    else
        return false;

    return false;
}



GA_Attribute  *
SOP_YAPS::replicateAttrIntoGdp (const GA_Attribute *attr, GU_Detail *targetGdp)
{
    UT_String name(attr->getName());
    GA_RWAttributeRef ref = targetGdp->addPointAttrib(attr);
    if(ref.isValid())
        return ref.getAttribute();
    else
        return 0;
}

bool 
SOP_YAPS::approveUserFloatIntAttribsOnlyCB (const GA_Attribute * 	atr, void * data)
{
    if(atr->getTupleSize() != 1)
        return false;
    if(atr->getStorageClass() == GA_STORECLASS_INT || atr->getStorageClass() == GA_STORECLASS_FLOAT)
        return true;
    else
        return false;

    return false;
}

bool 
SOP_YAPS::approveUserFloatIntScalarVectorAttribsOnlyCB (const GA_Attribute * 	atr, void * data)
{
    if(atr->getTupleSize() != 1)
        return false;
    if((atr->getStorageClass() == GA_STORECLASS_INT || atr->getStorageClass() == GA_STORECLASS_FLOAT)
            &&
            (atr->getTupleSize() == 1 || atr->getTupleSize() == 3)
            )
        return true;
    else
        return false;

    return false;
}


int 
SOP_YAPS::rampPresetsCallback (void *data, int index, fpreal32 time, const PRM_Template *tplate)
{
    SOP_YAPS *sop = (SOP_YAPS *)data;
    if(!sop)
        return 0;
    // Get ramps
    UT_Ramp ramp;
    sop->updateRampFromMultiParm(time, sop->getParm("prevclrramp"), ramp);
    // Set ramp preset
    fpreal32 blue[]    = {0.2, 0, 1, 1};
    fpreal32 cyan[]    = {0, 0.85, 1, 1};
    fpreal32 green[]   = {0, 1, 0.1, 1};
    fpreal32 yellow[]  = {0.95, 1, 0, 1};
    fpreal32 red[]     = {1, 0, 0, 1};
    fpreal32 magenta[] = {1, 0, 1, 1};
    fpreal32 white[]   = {1, 1, 1, 1};
    fpreal32 black[]   = {0, 0, 0, 1};
    //UT_FRGBA blue( 0.2, 0, 1, 1 );
    //UT_FRGBA cyan( 0, 0.85, 1, 1 );
    //UT_FRGBA green( 0, 1, 0.1, 1 );
    //UT_FRGBA yellow( 0.95, 1, 0, 1 );
    //UT_FRGBA red( 1, 0, 0, 1 );
    //UT_FRGBA magenta( 1, 0, 1, 1 );
    //UT_FRGBA white( 1, 1, 1, 1 );
    //UT_FRGBA black( 0, 0, 0, 1 );
    ramp.clearAndDestroy();
    switch(index)
    {
        case 0:
            // Blue To White
            ramp.addNode(0, blue);
            ramp.addNode(1, white);
            break;
        case 1:
            // Infreared
            ramp.addNode(0, blue);
            ramp.addNode(0.25, cyan);
            ramp.addNode(0.5, green);
            ramp.addNode(0.75, yellow);
            ramp.addNode(1, red);
            break;
        case 2:
            // White To Red
            ramp.addNode(0, white);
            ramp.addNode(1, red);
            break;
        case 3:
            // Grayscale
            ramp.addNode(0, black);
            ramp.addNode(1, white);
            break;
        case 4:
            // Black body
            ramp.addNode(0, black);
            ramp.addNode(0.33, red);
            ramp.addNode(0.66, yellow);
            ramp.addNode(1, white);
            break;
        case 5:
            // Two tone
            ramp.addNode(0, cyan);
            ramp.addNode(0.499, blue);
            ramp.addNode(0.5, magenta);
            ramp.addNode(0.501, red);
            ramp.addNode(1, yellow);
            break;
        default:
            // Grayscale
            ramp.addNode(0, black);
            ramp.addNode(1, white);
            break;
    }
    // Update ramp
    sop->updateMultiParmFromRamp(time, ramp, sop->getParm("prevclrramp"), false);

    return 1;
}

void 
SOP_YAPS::setParticlePrevClr (const GA_Offset ptOffset, const ParticleProperties &properties)
{
    if(m_prevclr_h.isValid())
    {
        float ramp_index, ramp_color[4];
        UT_Vector3 color, accel;
        switch(m_prevclrattr_prm)
        {
            case 0:
                // Speed
                ramp_index = SYSfit(properties.vel.length(), m_prevclrattrremapmin_prm,
                        m_prevclrattrremapmax_prm, 0, 1);
                m_prevclrramp_prm.rampLookup(ramp_index, ramp_color);
                color.assign(ramp_color[0], ramp_color[1], ramp_color[2]);
                break;
            case 1:
                // Age
                ramp_index = SYSfit(properties.age, m_prevclrattrremapmin_prm,
                        m_prevclrattrremapmax_prm, 0, 1);
                m_prevclrramp_prm.rampLookup(ramp_index, ramp_color);
                color.assign(ramp_color[0], ramp_color[1], ramp_color[2]);
                break;
            case 2:
                // Age Normalized
                ramp_index = properties.age / properties.life;
                m_prevclrramp_prm.rampLookup(ramp_index, ramp_color);
                color.assign(ramp_color[0], ramp_color[1], ramp_color[2]);
                break;
            case 3:
                // Velocity
                color = properties.vel;
                color.assign(SYSabs(color(0)), SYSabs(color(1)), SYSabs(color(2)));
                color.normalize();
                break;
            case 4:
                // Acceleration amount
                accel = m_gravity + (properties.force / properties.mass); 
                ramp_index = SYSfit(accel.length(), m_prevclrattrremapmin_prm,
                        m_prevclrattrremapmax_prm, 0, 1);
                m_prevclrramp_prm.rampLookup(ramp_index, ramp_color);
                color.assign(ramp_color[0], ramp_color[1], ramp_color[2]);
                break;
            case 5:
                // Collision
                ramp_index = float((properties.state & COLLIDED) == COLLIDED);
                m_prevclrramp_prm.rampLookup(ramp_index, ramp_color);
                color.assign(ramp_color[0], ramp_color[1], ramp_color[2]);
                break;
            case 6:
                // Custom
                if(m_prevattrf_h.isValid())
                    ramp_index = SYSfit(m_prevattrf_h.get(ptOffset), m_prevclrattrremapmin_prm,
                            m_prevclrattrremapmax_prm, 0, 1);
                else if (m_prevattrv_h.isValid())
                    ramp_index = SYSfit(m_prevattrv_h.get(ptOffset).length(), m_prevclrattrremapmin_prm,
                            m_prevclrattrremapmax_prm, 0, 1);
                else
                    break;

                m_prevclrramp_prm.rampLookup(ramp_index, ramp_color);
                color.assign(ramp_color[0], ramp_color[1], ramp_color[2]);
                break;

            default:
                break;
                // Nothing

        }

        m_prevclr_h.set(ptOffset, color);
    }

}

UT_String& 
SOP_YAPS::getOutliner()
{
    return m_outliner;
}


int 
SOP_YAPS::showOutlinerCallback (void *data, int index, fpreal32 time, const PRM_Template *tplate)
{
    SOP_YAPS *sop = (SOP_YAPS *)data;
    if(!sop)
        return 0;
    UT_String cmdstr("hou.ui.displayMessage(");
    cmdstr += sop->getOutliner().makeSmartQuotedString('\"', true);
    cmdstr += ")";
    sop->executePythonScript(cmdstr, OP_Context(time));
    return 0;
}


bool 
SOP_YAPS::addColliders (OP_Context &context)
{
    UT_String msg, err;
    if(m_debug_prm > 1)
        std::cout << "Adding colliders ..." << std::endl;
    // Clear colliders list
    if( !m_colliders.isEmpty( ) )
    {
        for( int i = 0; i < m_colliders.entries(); i++ )
            delete m_colliders(i);
    }
    m_colliders.clear();
    m_colliders.setCapacity(m_ncolliders_prm);
    // Outliner
    UT_String buf;
    m_outliner += "\n- Colliders:\n";

    for (int i = 0; i < m_ncolliders_prm; i ++)
    {
        msg.sprintf("Collider %d", i);
        err = msg;
        SOP_Node *sopnode = 0;
        OP_Node *tmp_node;
        bool enable = false;
        //const GU_Detail *collidergdp;
        GU_ConstDetailHandle collidergdp_hnd;

        // Enable collider
        enable = m_enablecollider_prm(i);

        // Get source gdp
        if(m_collideruseinput_prm(i))
        {
            tmp_node = this->getInput(COLLIDER);
            sopnode = 0;
            if(tmp_node)
            {
                UT_String path;
                tmp_node->getFullPath(path);
                err += " ,collider from ";
                err += path;
                sopnode = getSOPNode(path);

            }
            if( !sopnode )
            {
                // Init dummy collider
                Field *collider = new Field( m_substeps_prm, m_tinc );
                collider->setEnable( false );
                m_colliders.append( collider ); // keep m_colliders(i) == collider parm i
                continue;
            }
            bool changed;
            useInputSource(COLLIDER, changed, false);
        }
        else
        {
            sopnode = getSOPNode(m_collidersoppath_prm(i));
            if(!sopnode)
            {
                // Init dummy collider
                Field *collider = new Field( m_substeps_prm, m_tinc );
                collider->setEnable( false );
                m_colliders.append( collider ); // keep m_colliders(i) == collider parm i
                continue;
            }
            err += " ,collider from ";
            err += m_collidersoppath_prm(i);
            addExtraInput(sopnode, OP_INTEREST_DATA); 
        }

        collidergdp_hnd = sopnode->getCookedGeoHandle( context );
        if( !collidergdp_hnd.isValid() )
        {
            if(m_collideruseinput_prm(i))
                addError( SOP_ERR_INVALID_SRC, err.buffer() );
            else
                addError( SOP_ERR_BADNODE, err.buffer() );
            return false;
        }

        // Init collider
        Field *collider = new Field( collidergdp_hnd, Type::COLLISION, m_collisiontype_prm(i), 
                m_collisiongrp_prm(i).buffer(), m_collisionvelgrp_prm(i).buffer(), m_substeps_prm, m_tinc );

        collider->setEnable( enable );
        collider->setSOPNode( sopnode );
        collider->setTimeDep( collider->getSOPNode()->isTimeDependent( context ) );
        // Add collider
        //m_colliders.insert(collider, i);
        if( !updateFieldParms( collider, i, true, true ) )
        {
            addError(SOP_ERR_INVALID_SRC, "");
            return error();
        }

        if( collider->isEnable() && !collider->isValid() )
        {
            msg.sprintf("Invalid collider %d. Is the collision geometry not supported?", i);
            err += "\nAre volumes named correctly? Is collision geometry being cooked correctly";
            addWarning( SOP_ERR_INVALID_SRC, err.buffer() );
            // Outliner
            buf.sprintf("%*c- %d:\n", 2, ' ', i);
            buf += collider->fieldOutliner(4); // was m_colliders(i): not added yet
            m_outliner += buf;
            collider->setEnable( false );
            m_colliders.append( collider ); // keep m_colliders(i) == collider parm i
            continue;
        }

        // Add collider
        m_colliders.append( collider );

        if(m_debug_prm > 2)
        {
            UT_String path;
            sopnode->getFullPath(path);
            std::cout << "\tAdding collider " << i << ", from " << path << std::endl;
        }
        // Outliner
        buf.sprintf("%*c- %d:\n", 2, ' ', i);
        buf += m_colliders(i)->fieldOutliner(4);
        m_outliner += buf;

        /*
       if( m_colliders( i )->isEnable() )
            if( !updateCollider( i ) )
                return false;
                */
    }

    return true;
}


bool 
SOP_YAPS::updateColliders (const OP_Context &start, const OP_Context &end, 
                const uint sample, const OP_Context *start_cur, 
                const OP_Context *end_cur, const OP_Context *aux_cur)
{
    UT_String err;
    if(m_debug_prm > 1)
    {
        std::cout << "\t- Updating colliders ..." << std::endl;
        //std::cout << "\t\t- At time: " << start_cur->getFloatFrame() << std::endl;
    }
    if( m_outputprofile_prm )
        m_timer.addTiming("Update colliders");
    for(int i = 0; i < m_colliders.entries(); i++)
    {
        err.sprintf("Collider %d ", i);
        if(!(m_colliders( i )->isEnable(  ) && m_enablecollider_prm(i)))
            continue;

        // Update collider
        if( !updateCollider( i, start, end, sample, start_cur, end_cur, aux_cur ) )
            return false;
    }

    if( m_outputprofile_prm )
        m_timer.stopTimer("Update colliders");

    return true;
}

bool 
SOP_YAPS::updateCollider (const uint index, const GU_Detail *colliderGdp)
{
    if( m_debug_prm > 2 )
        std::cout << "\t\t- Update collider " << index << std::endl;

    if( !updateFieldParms( m_colliders( index ), index, true ) )
    {
        addError(SOP_ERR_INVALID_SRC, "");
        return error();
    }

    if( colliderGdp != 0 )
        m_colliders( index )->bind( colliderGdp );

    m_colliders( index )->setEnable( m_enablecollider_prm( index ) );

    return true;
}

bool 
SOP_YAPS::updateCollider( const uint index, const OP_Context &start, const OP_Context &end,
                const uint sample, const OP_Context *start_cur, 
                const OP_Context *end_cur, const OP_Context *aux_cur )
{
    if( m_debug_prm > 2 )
        std::cout << "\t\t- Update collider " << index << std::endl;


    OP_Context   start_cur_ctx( start ); /// Sample start time context
    OP_Context   end_cur_ctx( start ); /// Sample end time context
    OP_Context   aux_cur_ctx( start ); /// Previous sample end time context

    start_cur_ctx.setTimeDep( true );
    end_cur_ctx.setTimeDep( true );
    start_cur_ctx.setTime( start.getTime( ) + ( sample * m_tinc ) );
    end_cur_ctx.setTime( start_cur_ctx.getTime( ) + m_tinc );
    aux_cur_ctx.setTime( start_cur_ctx.getTime( ) + (m_tinc*.5) );
    //aux_cur_ctx.setTime( start_cur_ctx.getTime( ) - m_tinc );
    //mid_cur_ctx.setTime( start_cur_ctx.getTime( ) - m_tinc );

    // Update colliders parameters
    m_colliders( index )->setEnable( m_enablecollider_prm( index ) );
    if( !updateFieldParms( m_colliders( index ), index, true ) )
    {
        addError(SOP_ERR_INVALID_SRC, "");
        return error();
    }

    // Update geometry if needed
    if( m_colliders( index )->isTimeDep() && ( sample == 0 || m_colliders( index )->getAccurate( ) ) )
    {
        if( m_debug_prm > 2 )
            std::cout << "\t\t\t- Update collider geometry" << std::endl;

        if(m_collideruseinput_prm( index ))
        {
            bool changed;
            useInputSource(COLLIDER, changed, false);
            //std::cout << "Has collider changed?: " << changed << std::endl;
        }
        else
        {
            addExtraInput( m_colliders( index )->getSOPNode( ), OP_INTEREST_DATA ); 
        }

        if( m_colliders( index )->isAuxiliaryGeoNeeded() )
        {
            if( m_colliders( index )->getAccurate( ) && start_cur && end_cur  )
            {
                if( m_colliders( index )->isSecondayAuxiliaryGeoNeeded() ) 
                {
                    if (!m_colliders( index )->refreshGdpFromSOP( end_cur_ctx, true, &start_cur_ctx, &aux_cur_ctx ))
                    {
                        addError( SOP_ERR_INVALID_SRC, "" );
                        return error();
                    }
                }
                else
                {
                    if (!m_colliders( index )->refreshGdpFromSOP( end_cur_ctx, true, &start_cur_ctx ))
                    {
                        addError( SOP_ERR_INVALID_SRC, "" );
                        return error();
                    }
                }
            }
            else
            {
                if (!m_colliders( index )->refreshGdpFromSOP( end, true, &start ))
                {
                    addError( SOP_ERR_INVALID_SRC, "" );
                    return error();
                }
            }

        }
        else
        {
            if( m_colliders( index )->getAccurate( ) && end_cur)
            {
                if ( !m_colliders( index )->refreshGdpFromSOP( end_cur_ctx ) )
                {
                    addError( SOP_ERR_INVALID_SRC, "" );
                    return error();
                }
            }
            else
            {
                if ( !m_colliders( index )->refreshGdpFromSOP( end ) )
                {
                    addError( SOP_ERR_INVALID_SRC, "" );
                    return error();
                }
            }
        }
    }

    return true;
}

bool 
SOP_YAPS::releaseColliders ( const unsigned sample, const bool force )
{
    for(int i = 0; i < m_colliders.entries(); i++)
    {
        //std::cout << "\t\tRelease Collider " << i << std::endl;
        if( !m_colliders( i )->releaseField( sample, force ) )
        {
            addError( SOP_ERR_INVALID_SRC, "" );
            return error();
        }
        //if( !m_colliders( i )->isValid() )
            //std::cout << "Collider invalid after release" << std::endl;
    }
    return true;
}

bool 
SOP_YAPS::addFields (OP_Context &context)
{
    UT_String msg, err;
    if(m_debug_prm > 1)
        std::cout << "Adding fields ..." << std::endl;
    // Clear fields list
    if( !m_fields.isEmpty( ) )
    {
        for( int i = 0; i < m_fields.entries(); i++ )
            delete m_fields(i);
    }
    m_fields.clear();
    m_fields.setCapacity(m_nfields_prm);
    // Outliner
    UT_String buf;
    m_outliner += "\n- Fields:\n";

    for (int i = 0; i < m_nfields_prm; i ++)
    {
        msg.sprintf("Field %d", i);
        err = msg;
        SOP_Node *sopnode = 0;
        OP_Node *tmp_node;
        bool enable = false;
        GU_ConstDetailHandle fieldgdp_hnd;

        // Enable field
        enable = m_enablefield_prm(i);

        // Get source gdp
        if(m_fielduseinput_prm(i))
        {
            tmp_node = this->getInput(FIELD);
            sopnode = 0;
            if(tmp_node)
            {
                UT_String path;
                tmp_node->getFullPath(path);
                err += " ,field from ";
                err += path;
                sopnode = getSOPNode(path);

            }
            if( !sopnode )
            {
                // Init dummy field
                Field *field = new Field( m_substeps_prm, m_tinc );
                field->setEnable( false );
                m_fields.append( field ); // keep m_fields(i) == field parm i
                continue;
            }
            bool changed;
            useInputSource(FIELD, changed, false);
        }
        else
        {
            sopnode = getSOPNode(m_fieldsoppath_prm(i));
            if(!sopnode)
            {
                // Init dummy field
                Field *field = new Field( m_substeps_prm, m_tinc );
                field->setEnable( false );
                m_fields.append( field ); // keep m_fields(i) == field parm i
                continue;
            }
            err += " ,field from ";
            err += m_fieldsoppath_prm(i);
            addExtraInput(sopnode, OP_INTEREST_DATA); 
        }

        fieldgdp_hnd = sopnode->getCookedGeoHandle( context );
        if( !fieldgdp_hnd.isValid() )
        {
            if(m_fielduseinput_prm(i))
                addError( SOP_ERR_INVALID_SRC, err.buffer() );
            else
                addError( SOP_ERR_BADNODE, err.buffer() );
            return false;
        }

        // Init field
        Type field_type = Type::FIELD_NOT_SUPPORTED; 
        switch ( m_fieldbehaviour_prm(i) )
        {
            case 0:
                // Autodetect
                field_type = Type::FIELD_NOT_SUPPORTED;
                break;
            case 1:
                field_type = Type::FORCE;
                break;
            case 2:
                field_type = Type::ADVECT;
                break;
            case 3:
                field_type = Type::DRAG;
                break;
            case 4:
                field_type = Type::KILL;
                break;
            case 5:
                field_type = Type::DENSITY;
                break;
            case 6:
                field_type = Type::TARGET;
                break;
        }
        Field *field = new Field( fieldgdp_hnd, field_type, m_fieldtype_prm(i), 
                m_fieldgrp_prm(i).buffer(), 0, m_substeps_prm, m_tinc );

        field->setEnable( enable );
        field->setSOPNode( sopnode );
        field->setTimeDep( field->getSOPNode()->isTimeDependent( context ) );
        if( !updateFieldParms( field, i, false, true ) )
        {
            addError(SOP_ERR_INVALID_SRC, "");
            return error();
        }

        if( field->isEnable() && !field->isValid() )
        {
            //std::cout << "Invalid source!!!!!" << std::endl;
            msg.sprintf("Invalid field %d. Is the field geometry not supported?", i);
            err += "\nAre volumes named correctly? Is field geometry being cooked correctly";
            addWarning( SOP_ERR_INVALID_SRC, err.buffer() );
            // Outliner
            buf.sprintf("%*c- %d:\n", 2, ' ', i);
            buf += field->fieldOutliner(4); // was m_fields(i): not added yet
            m_outliner += buf;
            field->setEnable( false );
            m_fields.append( field ); // keep m_fields(i) == field parm i
            continue;
        }

        // insert field
        m_fields.append( field );

        if(m_debug_prm > 2)
        {
            UT_String path;
            sopnode->getFullPath(path);
            std::cout << "\tAdding field " << i << ", from " << path << std::endl;
        }
        // Outliner
        buf.sprintf("%*c- %d:\n", 2, ' ', i);
        buf += m_fields(i)->fieldOutliner(4);
        m_outliner += buf;

        if( m_fields( i )->isEnable() )
            if( !updateField( i ) )
                return false;
    }


    return true;
}

bool 
SOP_YAPS::updateFields (const OP_Context &start, const OP_Context &end, 
                const uint sample, const OP_Context *start_cur, 
                const OP_Context *end_cur, const OP_Context *prev_cur)
{
    UT_String err;
    if(m_debug_prm > 1)
        std::cout << "\t- Updating fields ..." << std::endl;
    if( m_outputprofile_prm )
        m_timer.addTiming("Update fields");
    for(int i = 0; i < m_fields.entries(); i++)
    {
        err.sprintf("Field %d ", i);
        if(!(m_fields( i )->isEnable(  ) && m_enablefield_prm(i)))
            continue;

        if( !m_fields( i )->isValid() )
        {
            UT_String path;
            m_fields( i )->getSOPNode()->getFullPath(path); 
            err += "from ";
            err += path;
            err += "\nAre volumes named correctly? Is collision geometry being cooked correctly";
            addWarning( SOP_ERR_INVALID_SRC, err.buffer() );
            continue;
        }

        // Update collider
        if( !updateField( i, start, end, sample, start_cur, end_cur, prev_cur ) )
            return false;
    }

    if( m_outputprofile_prm )
        m_timer.stopTimer("Update fields");

    return true;
}


bool 
SOP_YAPS::updateField (const uint index, const GU_Detail *fieldGdp)
{
    if( m_debug_prm > 2 )
        std::cout << "\t\t- Update field " << index << std::endl;

    if( !updateFieldParms( m_colliders( index ), index, false ) )
    {
        addError(SOP_ERR_INVALID_SRC, "");
        return error();
    }

    if( fieldGdp != 0 )
        m_fields( index )->bind( fieldGdp );

    m_fields( index )->setEnable( m_enablefield_prm( index ) );

    return true;
}

bool 
SOP_YAPS::updateField( const uint index, const OP_Context &start, const OP_Context &end,
                const uint sample, const OP_Context *start_cur, 
                const OP_Context *end_cur, const OP_Context *prev_cur )
{
    if( m_debug_prm > 2 )
        std::cout << "\t\t- Update field " << index << std::endl;


    OP_Context   start_cur_ctx( start ); /// Sample start time context
    OP_Context   end_cur_ctx( start ); /// Sample end time context
    OP_Context   prev_cur_ctx( start ); /// Previous sample end time context

    start_cur_ctx.setTimeDep( true );
    end_cur_ctx.setTimeDep( true );
    start_cur_ctx.setTime( start.getTime( ) + ( sample * m_tinc ) );
    end_cur_ctx.setTime( start_cur_ctx.getTime( ) + m_tinc );
    prev_cur_ctx.setTime( start_cur_ctx.getTime( ) - m_tinc );

    // Update colliders parameters
    m_fields( index )->setEnable( m_enablefield_prm( index ) );
    if( !updateFieldParms( m_fields( index ), index, false ) )
    {
        addError(SOP_ERR_INVALID_SRC, "");
        return error();
    }

    // Update geometry if needed
    if( m_fields( index )->isTimeDep() && ( sample == 0 || m_fields( index )->getAccurate( ) ) )
    {
        if( m_debug_prm > 2 )
            std::cout << "\t\t\t- Update field geometry" << std::endl;

        if(m_fielduseinput_prm( index ))
        {
            bool changed;
            useInputSource(FIELD, changed, false);
            //std::cout << "Has collider changed?: " << changed << std::endl;
        }
        else
        {
            addExtraInput( m_fields( index )->getSOPNode( ), OP_INTEREST_DATA ); 
        }

        if( m_fields( index )->isAuxiliaryGeoNeeded() )
        {
            if( m_fields( index )->getAccurate( ) && start_cur && end_cur  )
            {
                if( m_fields( index )->isSecondayAuxiliaryGeoNeeded() ) 
                {
                    if (!m_fields( index )->refreshGdpFromSOP( end_cur_ctx, true, &start_cur_ctx, &prev_cur_ctx ))
                    {
                        addError( SOP_ERR_INVALID_SRC, "" );
                        return error();
                    }
                }
                else
                {
                    if (!m_fields( index )->refreshGdpFromSOP( end_cur_ctx, true, &start_cur_ctx ))
                    {
                        addError( SOP_ERR_INVALID_SRC, "" );
                        return error();
                    }
                }
            }
            else
            {
                if (!m_fields( index )->refreshGdpFromSOP( end, true, &start ))
                {
                    addError( SOP_ERR_INVALID_SRC, "" );
                    return error();
                }
            }

        }
        else
        {
            if( m_fields( index )->getAccurate( ) && end_cur)
            {
                if ( !m_fields( index )->refreshGdpFromSOP( end_cur_ctx ) )
                {
                    addError( SOP_ERR_INVALID_SRC, "" );
                    return error();
                }
            }
            else
            {
                if ( !m_fields( index )->refreshGdpFromSOP( end ) )
                {
                    addError( SOP_ERR_INVALID_SRC, "" );
                    return error();
                }
            }
        }
    }

    return true;
}

bool 
SOP_YAPS::updateFieldParms (Field *field, int i, bool iscollider, bool iscreated)
{
    if( iscollider )
    {
        field->setCollisionThreshold( m_collisionthreshold_prm(i) );
        field->setCollisionOffset( m_collisionoffset_prm(i) );
        field->setCollisionRoughness( m_collisionroughness_prm(i) );
        field->setCollisionBounciness( m_collisionbounciness_prm(i) );
        field->setCollisionFriction( m_collisionfriction_prm(i) );
        field->setFieldScale( m_scalecolvel_prm(i) );
        if( iscreated )
        {
            field->setBehaviour( m_collisionbehaviour_prm(i) );
            field->setInvert( m_invertcollider_prm(i) );
            field->setAccurate( m_accuratecollider_prm(i) );
            field->setTimeIncrement( m_tinc );
        }
    }
    else
    {
        field->setFieldScale( m_scalefield_prm(i) );
        field->setFieldDirection( m_fielddir_prm(i) );
        field->setFieldMaxDist( m_fieldmaxdist_prm(i) );
        if( iscreated )
        {
            field->setBehaviour( m_fieldbehaviour_prm(i) );
            field->setInvert( m_invertfield_prm(i) );
            field->setAccurate( m_accuratefield_prm(i) );
            field->setTimeIncrement( m_tinc );
            field->setFieldApply( m_fieldapply_prm(i) );
            field->setFieldScaleByDist( m_fielddistscale_prm(i) );
            field->setFieldDistRamp( &m_fielddistscaleramp_prm(i) );
            field->setFieldAdvectType( m_fieldadvecttype_prm(i) );
        }

    }

    // Update from globals
    field->setSeed( m_seed );
    field->setGoalVel( m_goalvel_prm );

    return true;
}


bool 
SOP_YAPS::addTerrain (OP_Context &context)
{

    //GU_ConstDetailHandle terraingdp_hnd;
    UT_String msg, err;
    UT_String path;
    // Outliner
    UT_String buf;
    m_outliner += "\n- Terrain:\n";

    // Init Terrain
    m_terrain = Terrain();

    // Check if the terrain can be created
    if( !m_useterrain_prm )
        return true;
    if( !m_terrainsoppath_prm.isstring( ) )
        return false;
    if( !m_terrainsoppath_prm.length() )
        return true;

    if(m_debug_prm > 1)
        std::cout << "Adding Terrain ..." << std::endl;
    err += "Terrain from ";

    // Grab terrain node's geo
    err += m_terrainsoppath_prm;
    m_terrain.sopnode  = getSOPNode( m_terrainsoppath_prm );
    if( !m_terrain.sopnode )
    {
        // Init dummy field
        std::cout << err << " is not correct" << std::endl;
        return false;
    }

    m_terrain.gdp_hnd = m_terrain.sopnode->getCookedGeoHandle( context );
    if( !m_terrain.gdp_hnd.isValid() )
    {
        addError( SOP_ERR_BADNODE, err.buffer() );
        return false;
    }

    m_terrain.gdp_hnd.addPreserveRequest();
    m_terrain.gdp = m_terrain.gdp_hnd.gdp();
    if( !m_terrain.gdp_hnd.isValid( ) || !m_terrain.gdp ) {
        if( m_terrain.gdp_hnd.isValid() ) {
            m_terrain.gdp_hnd.removePreserveRequest();
            m_terrain.gdp_hnd = GU_ConstDetailHandle();
        }
        addError(SOP_ERR_BADNODE, err.buffer());
        return false;
    }

    GA_ROHandleS name(m_terrain.gdp->findPrimitiveAttribute("name"));
    const GEO_Primitive *prim = 0;
    bool terrainfound = false;
    if(name.isValid()) {
        GA_FOR_ALL_PRIMITIVES( m_terrain.gdp, prim ) {
            if( prim->getTypeId() == GA_PRIMVOLUME ) {
                UT_String vol_name(name.get(prim->getMapOffset()));
                if (vol_name.isstring()) {
                    if( vol_name == "height" ) {
                        GA_LocalIntrinsic intrinsicidx = prim->findIntrinsic 	( "volumevisualmode" );
                        UT_String volumevisualmode;
                        prim->getIntrinsic( intrinsicidx, volumevisualmode );
                        if( volumevisualmode != "heightfield" )
                            continue;
                        terrainfound = true; // Got the heightfield prim!
                        break;
                    }
                }
            }
        }
    }
    else {
        addError(SOP_ERR_BADNODE, "Terrain volume prims needs a valid name attribute" );
        return false;
    }
    if( terrainfound ) {
        m_terrain.primidx = prim->getMapIndex();
        m_terrain.prim = prim;
    }

    else {
        addError(SOP_ERR_BADNODE, "Couldn't find heighfield volume primitive.  Is there any volume called height? Or is the volume actually set to preview as heightfield?" );
        return false;
    }

    // Volume pos and xform
    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_terrain.prim;
    m_terrain.pos = m_terrain.gdp->getPos3( vol->getPointOffset( 0  ) );
    GA_LocalIntrinsic intrinsicidx = vol->findIntrinsic ( "transform" );
    vol->getIntrinsic( intrinsicidx, m_terrain.xform );
    m_terrain.xform.invert();

    // Add dependency with input node:
    addExtraInput(m_terrain.sopnode, OP_INTEREST_DATA);

    if(m_debug_prm > 2) {
        UT_String path;
        m_terrain.sopnode->getFullPath(path);
        std::cout << "\tFrom " << path << std::endl;
    }

    // Outliner
    //buf.sprintf("%*c- %d:\n", 2, ' ', i);
    buf += "\tFrom " ;
    buf += m_terrain.sopnode->getFullPath(path);
    m_outliner += buf;

    return true;
}


bool 
SOP_YAPS::updateTerrain ( const OP_Context &start, const OP_Context &end )
{

    UT_String err;
    char numstr[UT_NUMBUF];

    // Check if terrain can be updated
    if( !m_useterrain_prm )
        return true;
    if( !m_terrain.gdp_hnd.isValid() )
        return false;

    // Cook terrain geo for given context
    err += "Error updating Terrain at frame ";
    UT_String::itoa(numstr, start.getFrame( ));
    err += numstr;
    //std::cout << "Load terrain geo at time: " << start.getFloatFrame() << std::endl;
    m_terrain.gdp_hnd = m_terrain.sopnode->getCookedGeoHandle( const_cast<OP_Context&>( start ) );
    if( !m_terrain.gdp_hnd.isValid() ) {
        addError( SOP_ERR_BADNODE, err.buffer() );
        return false;
    }
    m_terrain.gdp = m_terrain.gdp_hnd.gdp();
    if( !m_terrain.gdp_hnd.isValid( ) || !m_terrain.gdp ) {
        if( m_terrain.gdp_hnd.isValid() ) {
            m_terrain.gdp_hnd.removePreserveRequest();
            m_terrain.gdp_hnd = GU_ConstDetailHandle();
        }
        addError(SOP_ERR_BADNODE, err.buffer());

        return false;
    }
    m_terrain.prim = static_cast<const GEO_Primitive*>(m_terrain.gdp->getPrimitiveByIndex( m_terrain.primidx ));


    // Volume pos and xform
    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_terrain.prim;
    m_terrain.pos = m_terrain.gdp->getPos3( vol->getPointOffset( 0  ) );
    GA_LocalIntrinsic intrinsicidx = vol->findIntrinsic ( "transform" );
    vol->getIntrinsic( intrinsicidx, m_terrain.xform );
    m_terrain.xform.invert();

    // MaxHeight
    intrinsicidx = vol->findIntrinsic ( "volumemaxvalue" );
    vol->getIntrinsic( intrinsicidx, m_terrain.maxheight );

    // Bbox
    intrinsicidx = vol->findIntrinsic ( "bounds" );
    vol->getIntrinsic( intrinsicidx, m_terrain.bbox, 6 );


    return true;
}
