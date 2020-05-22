/**
    * @file		YAPS_Types.h
    * @brief    Data types used in YAPS and its modules
    *
    * Created:	    November 12, 2014 - 12:22 PM
    *
    * Last Change: May 15, 2020 - 13:48 PM.
    *
*/

#ifndef __YAPS_TYPES_h__
#define __YAPS_TYPES_h__

// #####   HEADER FILE INCLUDES	    #########################################
#include <GA/GA_AttributeRefMap.h>
#include <GA/GA_Attribute.h>
#include <GA/GA_Handle.h>
#include <GU/GU_DetailHandle.h>
#include <GU/GU_Detail.h>

class SOP_Node;

// #####   MACROS		    #########################################

// #####   DATA TYPES		    #########################################

/// State
/// - MOVING: particle is in motion, advection and forces are done
/// - BIRTH: particle has just born at this time
/// - DEATH: particle age has exceed particle life span.
/// - STUCK: particle is stuck, not affected by advection or forces
/// - COLLIDED: particle has collided at this time
/// - SUBCOLLIDED: particle persistent collision state across subframes
/// - SPLITTED: particle has splitted into new particles
enum State
{
    MOVING      = 1,
    BIRTH       = 2,
    DEATH       = 4,
    STUCK       = 8,
    COLLIDED    = 16,
    SUBCOLLIDED = 32,
    SPLITTED    = 64
};

/// Different collisions behaviours
/// - No collision: no collision detection is done
/// - Collision are detected but particle motion is not modified
/// - Kill: particle is killed
/// - Bounce: motion is modified to simulate a bounce
/// - Stick: motion is modified to stick particle to collision point
/// - Split: particle splits into other particles
enum CollisionBehaviour
{
    NOCOLLISION = 0,
    PASSTHROUGH,
    KILL,
    BOUNCE,
    STICK,
    SPLIT
};

/// Axes
enum Axes
{
    _X,
    X,
    _Y,
    Y,
    _Z,
    Z
};

/// Input types
enum Inputs
{
    EMITTER = 0,
    COLLIDER,
    FIELD
};

/// Particle properties
/// Minimum particle attributes needed by the solver
/// Is all the particle information needed by the solver to solve this particle
/// in every sim step.
/// - id: particle unique id
/// - age: time in secons 
/// - life: Maximum time allowed in the sime i nseconds. Life span or expectancy.
/// - pos: current position of the particle. This is what is updated in the
/// solver
/// - initpos: initial position at the start of the sim step. Not uptaded duting
/// solving.
/// - vel: current velocity of the particle. Updated in the solver.
/// - force: current force applied to the particle. Updated in the solver.
/// - mass: particle mass
/// - drag: particle drag force scale.
/// - state: particle state in the solver. Update by the solver.
/// - colN: collision normal.
/// - colP: collision position.
/// - colUVW: collision UVW.
struct ParticleProperties
{
    uint       id;
    fpreal32   age;
    fpreal32   life;
    UT_Vector3 pos;
    UT_Vector3 initpos;
    UT_Vector3 vel;
    UT_Vector3 force;
    fpreal32   mass;
    fpreal32   drag;
    fpreal32   bounciness;
    fpreal32   friction;
    char       state;
    UT_Vector3 colN;
    UT_Vector3 colP;
    UT_Vector3 colUVW;

    ParticleProperties():
        force(0, 0, 0), state(0), colN(0, 0, 0), colP(0, 0, 0), colUVW(0, 0, 0), mass( 1 ), 
        drag( 0 ), bounciness( 1 ), friction( 0 ) 
    {}
};

/// Emitter
/// Emitter properties
/// - enable: whether or not the emitter is enable
/// - sopnode: SOP node with the geo for sourcing
/// - gdp: emitter detail geo
/// - refmap: attributes references map
/// - accurateEmission: whether or not emitter needs to be sampled at subframes
/// - sourceptnum: point index for next point source
/// - hasV: gdp has velocity attribute
/// - hasN: gdp has normal attribute
/// - emitattrF_h: handle for float emit attribute
/// - emitattrI_h: handle for int emit attribute
/// - groups: groups created by this emitter
/// - srcgroups: correspondance with source point groups
struct Emitter
{
    bool enable;
    SOP_Node *sopnode;
    const GU_Detail *gdp;
    GU_ConstDetailHandle gdp_hnd;
    GA_AttributeRefMap  refmap;
    //GA_AttributeFilter  filter;
    bool accurateEmission;
    GA_Index  sourceptnum; // Source point to birth from
    bool hasV;
    bool hasN;
    GA_ROHandleF emitattrF_h;
    GA_ROHandleI emitattrI_h;
    UT_Array<GA_ElementGroup*> groups;
    UT_Array<const GA_ElementGroup*> srcgroups;
    bool is_time_dependent;

    Emitter():
        gdp(0), gdp_hnd( GU_ConstDetailHandle() ), accurateEmission(false), sourceptnum(0),
        hasV(false), hasN(false), sopnode(0), enable(false), is_time_dependent( false )
    {}

    Emitter(const GU_Detail *gdp):
        gdp(gdp), gdp_hnd( GU_ConstDetailHandle() ), refmap(*gdp), accurateEmission(false), 
        sourceptnum(0), hasV(false), hasN(false), sopnode(0), enable(false), is_time_dependent( false )
    {}

    ~Emitter()
    {
        if( gdp_hnd.isValid( ) )
        {
            if( gdp_hnd.getPreserveRequest() )
                gdp_hnd.removePreserveRequest();
            gdp_hnd.unlock( gdp );
            gdp_hnd = GU_ConstDetailHandle();
            gdp = 0;
        }
    }
};

// Terrain properties
// - enable: whether or not the terrain collider is enabled
// - sopnode: SOP node with the Terrain volume geo
// - gdp_hnd: handler for Terrain detail
// - gdp: Terrain detail
// - primidx: index of primitive in the detail with the height volume
// - pos: volume centroid position
// - xform: volume primitive inverse intrinsic transform
// - prim: Terrain volume primitive
// - maxheight: heightfield max value
// - bbox: heighfield bounding box
// - bounciness: Terrain collision bounciness
// - friction: Terrain collison friction
// - roughness: Terrain collision roughness
struct Terrain
{
    bool enable;
    SOP_Node *sopnode;
    GU_ConstDetailHandle gdp_hnd;
    const GU_Detail *gdp;
    GA_Index primidx;
    UT_Vector3 pos;
    UT_Matrix3 xform;
    const GEO_Primitive *prim;
    float maxheight;
    fpreal64 bbox[6];
    float bounciness, friction, roughness;

    Terrain():
        sopnode( 0 ), enable( false ), gdp_hnd( GU_ConstDetailHandle() ), gdp ( NULL ),
        prim( NULL ), bounciness( 0.1 ), friction( 0.9 ), roughness( 0.5 )
    {}

    ~Terrain()
    {
        if( gdp_hnd.isValid( ) )
        {
            if( gdp_hnd.getPreserveRequest() )
                gdp_hnd.removePreserveRequest();
            //gdp_hnd.unlock( gdp );
            gdp_hnd = GU_ConstDetailHandle();
            //gdp = 0;
        }

    }

};

// #####   TYPE DEFINITIONS		#####################################

// #####   VARIABLES		#############################################
static const float tol = 1e-1F;

// #####   FUNCTION DECLARATIONS	    #################################

#endif
