/** Particle system that advects particles using noise fields and/or fluids.
 * Emit particles from points. Some basic emission options supported.
 * The advection could be done in three modes: position, velosity and forces
 * Both, procedural noise, or a volume that contains three primitives that defines a velocity vector field could be used for the advection.
 * Extra vorticle forces/bvelocities could be created.
 * Only some attributes for particles will exists: life, id, v, accel, pscale, Cd, Alpha
 * This code is originally based on the Simple Particle system from Side Effects Software.
 */


#ifndef __SOP_Phenomenon_h__
#define __SOP_Phenomenon_h__

#include <UT/UT_DSOVersion.h>
#include <SOP/SOP_Node.h>
#include "profile.h"


#define INT_PARM(name, idx, vidx, t)	\
    return evalInt(name, &myOffsets[idx], vidx, t);

#define FLT_PARM(name, idx, vidx, t)	\
    return evalFloat(name, &myOffsets[idx], vidx, t);

#define BUILDSTAMP ( __DATE__ " " __TIME__ )

#define PI_180      0.017453293
// TODO: Pass this macro to static function
#define TO_RAD(deg) deg * PI_180      
//inline static float TO_RAD(deg)
//{
    //return deg * PI_180;
//}


class GEO_ParticleVertex;
class GEO_PrimParticle;
class GU_RayIntersect;
class UT_AutoInterrupt;

using pgp::Profile;

/// Set of flags to control what parts needs a reset 
struct ResetFlags
{
    bool system;
    bool visualization;

    // struct initializer
    ResetFlags():
        system(false),
        visualization(false){}
};

/// Flags for data that needs to be updated 
struct ParticleUpdateFlags
{
};


/// State
/// - moving: particle is in motion, advection and forces are done
/// - birth: particle has just born at this time
/// - death: particle age has exceed particle life span.
/// - stuck: particle is stuck, not affected by advection or forces
/// - collided: particle has collided at this time
/// - split: particle has splitted into new particles
enum State
{
    MOVING   = 1,
    BIRTH    = 2,
    DEATH    = 4,
    STUCK    = 8,
    COLLIDED = 16,
    SPLITTED = 32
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

/// Particle properties
struct ParticleProperties
{
    uint id;
    fpreal32 age;
    fpreal32 life;
    UT_Vector3 pos;
    UT_Vector3 vel;
    UT_Vector3 force;
    char state;
    UT_Vector3 colN;

    ParticleProperties():
        force(0, 0, 0), state(0), colN(0, 0, 0)
    {}
};

class SOP_Phenomenon : public SOP_Node
{
    public:
        SOP_Phenomenon(OP_Network *net, const char *name, OP_Operator *op);
        virtual ~SOP_Phenomenon();

        static PRM_Template     myTemplateList[];
        static OP_Node		*myConstructor(OP_Network*, const char *, OP_Operator *);

    protected:
        virtual unsigned	disableParms();
        virtual const char      *inputLabel(unsigned idx) const;
        /** This method is created so that it can be called by handles.  
         * It only cooks the input group of this SOP.  
         * The geometry in this group is the only geometry manipulated by this SOP.
         */
        virtual OP_ERROR cookInputGroups(OP_Context &context, int alone = 0);


        void		        birthParticle(double sampleTime);
        /// DEPRECATED
        int			moveParticle(GA_Offset ptoff, const UT_Vector3 &vel, double sampleTime);

        void		        initSystem();
        void		        timeStep(double sampleTime);


        /**
            * @brief Main cook callback 
            *
            * This is the callback used by Houdini to cook out operator
            *
            * @param context execution context, time, thread, etc ...
            *
            * @return Error code OP_ERROR
         */
        virtual OP_ERROR	cookMySop(OP_Context &context);

        /**
            * @brief First guide geo cook callback 
            *
            * The first guide geo will be only preview options for the particle
            * system itself
            *
            * @param context execution context, time, thread, etc ...
            *
            * @return Error code OP_ERROR
         */
        virtual OP_ERROR	cookMyGuide1(OP_Context &context);

        /**
            * @brief Second cook callback 
            *
            * The second guide geo is auxiliary geometry used in the simulation
            * like ground or domain
            *
            * @param context execution context, time, thread, etc ...
            *
            * @return Error code OP_ERROR
         */
        virtual OP_ERROR	cookMyGuide2(OP_Context &context);

    private:
        static const char* m_version;
        const  GU_Detail        *m_pOriginalSourceGdp; // Original source geometry
        const  GU_Detail        *m_pSourceGdp;         // Source geometry that will be used
        GU_Detail        m_pSourceCopyGdp;      // Copy of the source geo, i ncase we need to manipulate it
        GA_Index         m_sourceNum; // Source point to birth from
        GU_RayIntersect  *m_pCollider;
        GEO_PrimParticle *m_pParticleSystem;
        CH_Manager       *chman; // Channel manager has time info for us
        //double                  timeStep;               // Frame time step. 1 / $FPS
        double           m_tinc;         // Simulation time increment. secsPerSample / substeps
        double           m_now;             // Current cook time
        double           m_lastCookTime;    // Last cooked time
        uint             m_particleIndexIt;         // Index iterator to add particles id
        uint             m_seed;            // Sim seed, this change everytime a rand is generated
        float            m_carryOnParticle; // Decimal part of particle generation. Used for time based birth.
        ResetFlags m_parmsdirty; /// Whether or not certain parameters force resets

        // Attributes
        GA_ROHandleV3           m_sourcev_h;		// Velocity attrib in source
        GA_RWHandleV3           m_v_h;	                // My velocity
        GA_RWHandleF            m_life_h;		// My life
        GA_RWHandleF            m_age_h;        // My age 
        GA_RWHandleI            m_id_h;		        // My id
        GA_RWHandleI            m_state_h;       // My state
        GA_RWHandleI            m_born_h;		        // Born state
        GA_RWHandleI            m_dead_h;		        // Death state
        GA_RWHandleI            m_stuck_h;		        // Stuck state
        GA_RWHandleI            m_collided_h;		        // Collided state
        GA_RWHandleI            m_split_h;		        // Split state
        GA_RWHandleI            m_hascollided_h;		        // Has collided collision attr
        GA_RWHandleV3           m_colN_h;		        // Collision normal attr
        GA_RWHandleF            m_speed_h;		        // Speed attr



        static int		        *m_offsets;

        /**
            * @var m_domainOnverseXform
            * Domain inverse transform
         */
        UT_XformOrder m_xformOrder;

        /**
            * @var m_domainXform
            * Domain transform
         */
        UT_Matrix4 m_domainXform;

        /**
            * @var m_domainInverseXform
            * Domain inverse transform
         */
        UT_Matrix4 m_domainInverseXform;

        /**
            * @var m_domainNoScaleXform
            * Domain transform without scale component
         */
        UT_Matrix4 m_domainNoScaleXform;

        /**
            * @var m_domainNoScaleInverseXform
            * Domain inverse transform without scale component
         */
        UT_Matrix4 m_domainNoScaleInverseXform;
        
        /**
            * @var m_domainOnlyRotXform
            * Domain transform without scale component
         */
        UT_Matrix4 m_domainOnlyRotXform;

        /**
            * @var m_domainOnlyRotInverseXform
            * Domain inverse transform without scale component
         */
        UT_Matrix4 m_domainOnlyRotInverseXform;

        /**
            * @var m_groundN
            * Ground normal
         */
        UT_Vector3 m_groundN;
        

        // Groups
        /// This is the group of geometry to be manipulated by this SOP and cooked
        /// by the method "cookInputGroups".
        const GA_PointGroup	    *m_pSourceGrp;
        static const char       *m_justBornGrpName;       // Just born point group
        GA_PointGroup           *m_pJustBornGrp;           

        //
        // Parameters
        //
        static const int        NUMPARM;                // Number of parameters
        // Names
        static PRM_Name         m_names[];
        static PRM_Name         m_simSwitcher_names;
        static PRM_Name         m_emitters_names[];
        static PRM_Name         m_colliders_names[];
        static PRM_Name         m_fields_names[];
        static PRM_Name         m_simulation_names[];
        static PRM_Name         m_solver_names[];
        static PRM_Name         m_attributes_names[];
        static PRM_Name         m_cvex_names[];
        static PRM_Name         m_visualization_names[];
        // Defaults
        static PRM_Default      m_defaults[];
        static PRM_Default      m_zeroVectorDefaults[];
        static PRM_Default      m_oneVectorDefaults[];
        static PRM_Default      m_simSwitcherDefaults[];
        static PRM_Default      m_attributesSwitcherDefaults[];
        static PRM_Default      m_emitters_defaults[];
        static PRM_Default      m_colliders_defaults[];
        static PRM_Default      m_fields_defaults[];
        static PRM_Default      m_simulation_defaults[];
        static PRM_Default      m_solver_defaults[];
        static PRM_Default      m_attributes_defaults[];
        static PRM_Default      m_cvex_defaults[];
        static PRM_Default      m_visualization_defaults[];
        // Ranges
        static PRM_Range        m_01R_range; 
        static PRM_Range        m_substeps_range; 
        static PRM_Range        m_life_range; 
        static PRM_Range        m_lifevar_range; 
        static PRM_Range        m_maxparticles_range; 
        // Menus
        static PRM_ChoiceList   m_birthType_menu;
        static PRM_Item         m_birthType_menu_items[];
        static PRM_ChoiceList   m_debug_menu;
        static PRM_Item         m_debug_menu_items[];
        static PRM_ChoiceList   m_collisionbehaviour_menu ;
        static PRM_Item         m_collisionbehaviour_menu_items[];
        // Help
        static const char       *m_start_help, *m_substeps_help; 
        static const char       *m_randomEmit_help, *m_birthType_help, *m_birth_help, *m_justBornGrp_help, *m_life_help;
        static const char       *m_lifevar_help, *m_inheritvel_help, *m_vel_help, *m_var_help;
        static const char       *m_gravity_help, *m_useground_help, *m_groundheight_help, *m_groundbehaviour_help;
        static const char       *m_usedomain_help, *m_domaincenter_help, *m_domainrotate_help, *m_domainsize_help, *m_domainbehaviour_help;
        static const char       *m_domainx_help, *m_domainnegx_help, *m_domainy_help, *m_domainnegy_help, *m_domainz_help, *m_domainnegz_help;
        static const char       *m_groundroughness_help, *m_groundbounciness_help, *m_groundfriction_help, *m_domainroughness_help, *m_domainbounciness_help, *m_domainfriction_help;
        static const char       *m_stateattrs_help, *m_collisionattrs_help, *m_speed_help;
        static const char       *m_seed_help, *m_maxparticles_help, *m_goalvel_help, *m_debug_help;
        static const char       *m_ignoremass_help, *m_mass_help, *m_ignoredrag_help, *m_drag_help;
        static const char       *m_enableguides_help, *m_groundsize_help, *m_grounddiv_help, *m_domaindiv_help;
                      
        static         const char       *resetSystemParmsNames[];
        static         const uint       resetSystemParmsN;
        static         const char       *resetVisualizationParmsNames[];
        static         const uint       resetVisualizationParmsN;
        UT_StringArray resetSystemParms, resetVisualizationParms;

        // Disable
        static PRM_Conditional  m_groundsize_disable, m_grounddiv_disable, m_domaindiv_disable;
        static PRM_Conditional  m_useground_disable, m_usedomain_disable, m_usegroundbounce_disable, m_usedomainbounce_disable;
        static PRM_Conditional m_mass_disable, m_drag_disable;

        // Values
        UT_String               m_sourceGrpName_prm;
        bool                    m_justBornGrp_prm, m_randomEmit_prm;
        int                     m_start_prm, m_substeps_prm, m_seed_prm, m_birthType_prm, m_birth_prm;
        int                     m_debug_prm, m_maxparticles_prm, m_enableguides_prm, m_groundsize_prm;
        int                     m_grounddiv_prm, m_domaindiv_prm, m_useground_prm, m_groundbehaviour_prm;
        int                     m_usedomain_prm, m_domainbehaviour_prm, m_domainx_prm, m_domainnegx_prm;
        int                     m_domainy_prm, m_domainnegy_prm, m_domainz_prm, m_domainnegz_prm;
        float                   m_life_prm, m_lifevar_prm, m_inheritvel_prm, m_vel_prm[3], m_var_prm[3], m_gravity_prm[3];
        float                   m_groundheight_prm, m_domaincenter_prm[3], m_domainrotate_prm[3], m_domainsize_prm[3];
        float                   m_groundroughness_prm, m_groundbounciness_prm, m_groundfriction_prm, m_domainroughness_prm, m_domainbounciness_prm, m_domainfriction_prm;
        float                   m_goalvel_prm;
        int                     m_stateattrs_prm, m_collisionattrs_prm, m_speed_prm;

        // For profiling
        Profile                 *m_timer; //Simple timer for profiling






        // This variable is used together with the call to the "checkInputChanged"
        // routine to notify the handles (if any) if the input has changed.
        GU_DetailGroupPair	 myDetailGroupPair;

        /**
            * @brief Get node parameters values
            *
            * @param now time to sample parameters
            *
            * @return struct with all flags indicating what areas of the
            * operator need to be reset
         */
        ResetFlags updateParametersValues (double now);

        /**
            * @brief Whether the GDP is correctly initialised 
            *
            * This is used to know if the GDP for some reason is not correct and
            * the whole system needs to be reset.
            * At the moment these are the conditions needed to know that the
            * particle system has been correctly initialised:
            * - There is at least one particle system primitive
            * - There is at least 6 point attributes (P, Pw, id, v, life, age)
            * 
            * @return true if it is correct, false otherwise
         */
        bool isGdpCorrectlyInitialised ();

        /**
            * @brief Update particle properties 
            *
            * This function is called every time a particle is going to be
            * processed.
            * It updates the properties struct using information from particle
            * attributes or other sources
            *
            * @param properties properties struct to modify
            * @param ptOffset particle offset
            *
            * @return void
         */
        void updateParticleProperties (ParticleProperties &properties, const GA_Offset ptOffset);

        /**
            * @brief Update particle attributes 
            *
            * This function is called every time a particle has been processed
            * and the results needs to be dumped into attributes
            *
            * @param properties particle properties struct
            * @param ptOffset particle offset
            *
            * @return void
         */
        void updateParticleAttributes (const ParticleProperties &properties, const GA_Offset ptOffset);

        /**
            * @brief Solve collisions with simulation ground 
            *
            * Check whether or not particle has collided with simulation ground.
            * If collision has happened update velocity according and fix
            * particle position.
            * This function updates pos and vel from the parameters
            *
            * @param properties particle properties
            * @param groundHeight ground position in Y
            *
            * @return true if collision has happened
         */
        bool solveGroundCollision (ParticleProperties &properties, const float groundHeight=0.0);

        /**
            * @brief Solve collisions with simulation domain
            *
            * Check whether or not particle has collided with simulation ground.
            * If collision has happened update velocity according and fix
            * particle position.
            * This function updates pos and vel from the parameters
            *
            * @param properties particle properties
            * @param center domain center
            * @param rot domain rotation, in case is not axis aligned
            * @param size domain dimensions
            *
            * @return true if collision has happened
         */
        bool solveDomainCollision (ParticleProperties &properties);

        /**
            * @brief Calculate reflect direction 
            *
            * Calculate reflect vector given an initial direction and a surface
            * normal. Mostly used to calculate collisions vectors.
            *
            * @param incident incident vector
            * @param normal normal vector
            *
            * @return Reflected vector normalized
         */
        UT_Vector3 reflectVector (const UT_Vector3 &incident, const UT_Vector3 &normal);

        /**
            * @brief Modifies incoming velocity to simulate a collision 
            *
            * Simulates collisions calculating a new velocity based on the
            * incoming vel, collision normals and bounciness and friction
            * values.
            * This function modifies the incoming (original) velocity.
            * Bounciness is a factor to see how much normal velocity is
            * preserved after collision.
            * In a similar way friction controls how much tangential velocity is
            * preserved.
            * If velocity magnitude is less than goalvel, bounciness and
            * friction wont be used.
            *
            * @param vel is the incoming velocity
            * @param colN is the collision normal
            * @param bounciness is the collision material bounciness
            * @param friction is the collision material friction
            * @param goalvel velocity threshold to apply bounciness and friction
            * @param roughness simulate collision surface roughness adding a
            * random orientation variance to collisions.
            *
            * @return void
         */
        void solveCollisionVel (UT_Vector3 &vel, const UT_Vector3 colN, const fpreal32 bounciness,
                const fpreal32 friction, const float goalvel=0, const float roughness=0);

        /**
            * @brief Initialise anything needed to calculate time step 
            *
            * Anything that needs to be initilised or reset to calculate current
            * step.
            * At the moment this is what is done:
            * - Clear justBorn group
            *
            * @return void
         */
        void initTimeStep ();
};

#endif
