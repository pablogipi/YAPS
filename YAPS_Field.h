/**
 * @file		YAPS_Field.h
 * @brief       Class to represent simulation fields
 *
 * @detail      Fields are use to affect particles, define volumes
 * that can do different things on the particle behaviour, from collisions,
 * to advect or force fields, etc ...
 * This class tries to abstract the use of fields and make it easier to
 * integrate them into the solver.
 *
 * Created:	    November 06, 2014 - 11:03 AM
 *
 * Last Change: May 18, 2020 - 13:48 PM.
 *
 */

#ifndef __YAPS_FIELD_h__
#define __YAPS_FIELD_h__

// #####   HEADER FILE INCLUDES	    #########################################
// HDK
#include <GEO/GEO_MetaExpr.h>
#include <GEO/GEO_PointTree.h>

#include "YAPS_Types.h"

class GU_Detail;
class SOP_Node;
class TS_MetaExpression;
class GU_RayIntersect;
class UT_Ramp;

// #####   MACROS		    #########################################

// #####   DATA TYPES		    #########################################
/// Geometries types supported for fields
/// - GEO_NOT_SUPPORTED: generic not detected/supported geo
/// - SDF: signed distant field volume, level set
/// - FOG: regular float volume
/// - HEIGHFIELD: 2D float volume that represents heighfields for terrains
/// - META: metaballs
/// - POLY: surfaces, polygons, nurbs, polysoups, etc ...
/// - PTC: point cloud
// TODO: Add point cloud
enum class GeoType : char
{
    GEO_NOT_SUPPORTED = 0,
    SDF,
    FOG,
    TERRAIN,
    META,
    POLY,
    PTC
};


/// Fields types
// TODO: Document what is every type of field
enum class Type : char
{
    FIELD_NOT_SUPPORTED = 0,
    DENSITY,
    COLLISION,
    FORCE,
    ADVECT,
    KILL,
    DRAG,
    TARGET
};

/// Field super type, what is the overall effect of the field.
/// Overall type is a more generic way to classify fields, at the moment
/// fields are basically separated into  fields that affects motion (vel
/// and/or force ) or particle state, like kill.
/// - MOTION: field affects velocity or force
/// - STATE: field affects particle state only, like kill.
enum class OverallType : char
{
    NONE = 0,
    MOTION,
    STATE
};

// #####   TYPE DEFINITIONS		#####################################

// #####   VARIABLES		#############################################

// #####   FUNCTION DECLARATIONS	    #################################


/** Simulation field representation
 * Fields are use to affect particles, define volumes
 * that can do different things on the particle behaviour, from collisions,
 * to advect or force fields, etc ...
 * This class tries to abstract the use of fields and make it easier to
 * integrate them into the solver.
 */
class Field
{
    public:

        /*
         * @brief Default constructor
         *
         * Only subteps and time increment are needed to manage field geometry refresh
         * correctly
         *
         * @param substeps simulation substeps
         * @param tinc simulation  time increment
         */
        Field ( int substeps=1, double tinc=0 );

        /*
         * @brief Constructor with some initializations
         *
         * @param gdpHnd field initial geometry handle
         * @param field_type initial field type
         * @param type_hint geo type hint ( see getGeoType() ):
         *  - 0: autodetect. Default
         *  - 1: Volume SDF
         *  - 2: Volume FOG
         *  - 3: Metaballs
         *  - 4: Polygons. Surfaces in general.
         * @param substeps simulation substeps
         * @param tinc simulation  time increment
         *
         */
        Field (GU_ConstDetailHandle gdpHnd, Type field_type=Type::FIELD_NOT_SUPPORTED, int type_hint=0,
                const char* primgrp=0, const char *primvelgrp=0, int substeps=1, double tinc=0);

        ~Field ();

        /**
         * @brief Utility function to know geometry type 
         *
         * This function can be used inside or outside the class (static).
         * It is useful to know what kind of geometry is inside a detail.
         * The type_hint parameter can be used to force a particular type of
         * primitives. In this case the function will try to test if the hint
         * geometry can be found in the current detail.
         * If geometry cant be found for the given hint then
         * GEO_NOT_SUPPORTED will be returned.
         * If type_hint is 0, autodetect, the function test first primitive 
         * type to guess the geometry type, so
         * it assumes there is no mix of primtive types.
         *
         * @param mygdp detail to test
         * @param type_hint geo type hint:
         *  - 0: autodetect. Default
         *  - 1: Volume SDF
         *  - 2: Volume FOG
         *  - 3: Metaballs
         *  - 4: Polygons. Surfaces in general.
         *
         * @return GeoType
         */
        static GeoType getGeoType (const GU_Detail *mygdp, int type_hint=0) ;

        /**
         * @brief Utility function to guess field type 
         *
         * This function tries to guess what is the field type based on the
         * type of geometry. 
         * Is far from being perfect but it can make a good guess in many
         * situations.
         *
         * @param mygdp detail to test
         *
         * @return Type
         */
        Type guessFieldType ( const GU_Detail *mygdp ) ;

        /**
         * @brief Utility function to get field overall type
         *
         * Overall type is a more generic way to classify fields, at the moment
         * fields are basically separated into  fields that affects motion (vel
         * and/or force ) or particle state, like kill.
         *
         * They are used in different stages of the aprticle processing to
         * filter what fields are going to be applied.
         *
         * Overall type is get from the field type.
         *
         *
         * @param type field type
         *
         * @return Overall Type
         */
        static OverallType getOverallType ( Type type ) ;

        /**
         * @brief Utility function to know is the field mainly affects motion
         *
         * @return True if overall type for the field is MOTION
         */
        bool isMotionField ( )
        {
            return m_overalltype == OverallType::MOTION;
        }

        /**
         * @brief Utility function to know is the field mainly affects particle
         * state
         *
         * @return True if overall type for the field is STATE
         */
        bool isStateField ( )
        {
            return m_overalltype == OverallType::STATE;
        }

        /**
         * @brief Check if field type and geo type are compatible 
         *
         * Field type can be set by the user, or just guessed by the
         * constructor. This check whether or not geometry type ans field
         * type are compatible, trying to avoid future issues.
         * It is useful to call to this function after using the class
         * constructor or after updating the detail for the field.
         *
         * @return bool
         */
        bool validateField () ;

        /**
         * @brief Check if field is validated
         *
         * This function just return the result of the latest call to
         * validateField().
         * The idea is that every time the detail is updated validateField()
         * is called.
         * Then whenever validation needs to be checked, isValid() is called.
         * It also check if there is geometry available for the field.
         *
         * @return bool
         */
        bool isValid () const;

        /**
         * @brief set field time dependent flag
         *
         * If a field is set as time dependent it's detail could be update as needed
         *
         * @param isTimeDep flag value for time dependent.
         *
         * @return void
         */
        void setTimeDep( bool isTimeDep=false );

        /**
         * @brief get time dependency flag
         *
         * @return bool
         */
        bool isTimeDep(  );

        /**
         * @brief Bind field to a new detail
         *
         * Update geometry used by the field, bind to a new gdp.
         *
         * @return bool
         */
        bool bind( const GU_Detail *newgdp );

        /**
         * @brief set field enable state
         *
         * @param enable state for field anable
         *
         * @return void
         */
        void setEnable( bool enable=true );

        /**
         * @brief get field enable state
         *
         * @return bool
         */
        bool isEnable(  ) const;

        /**
         * @brief set field seed
         *
         * @param seed new seed for random calculations
         *
         * @return void
         */
        void setSeed( unsigned seed=0 );

        /**
         * @brief get seed
         *
         * @return unsigned
         */
        unsigned getSeed(  ) const;

        /**
         * @brief set field goal vel for particle
         *
         * @param goalvel new goal velocity for particle
         *
         * @return void
         */
        void setGoalVel( float goalvel=0 );

        /**
         * @brief get goal vel
         *
         * @return float
         */
        float getGoalVel(  ) const;

        /**
         * @brief set whether or not field requires accurate geo
         *
         * If the field needs so sample it's geometry at subsamples this
         * will be set to 1.
         *
         * @param accurate boolean to enable/disable accurate state
         *
         * @return void
         */
        void setAccurate( bool accurate=false );

        /**
         * @brief get whether or not field requires accurate geo
         *
         * @return bool
         */
        bool getAccurate(  ) const;

        /**
         * @brief set whether or not field requires invert values.
         *
         * For SDF field the oppsite sign will be used, for scalar density
         * fields the complement.
         *
         * @param invert boolean to set whether or not do values invert
         *
         * @return void
         */
        void setInvert( bool invert=false );

        /**
         * @brief get whether or not field requires invert
         *
         * @return bool
         */
        bool getInvert(  ) const;

        /**
         * @brief set collision behaviour
         *
         * Collision behaviours:
         * - 0: No collisions
         * - 1: Pass Through
         * - 2: Kill On Collision
         * - 3: Bounce
         * - 4: Stick
         * - 5: Split
         *
         * @param type collision behaviour type
         *
         * @return void
         */
        void setBehaviour( int type=0 );

        /**
         * @brief set collision behaviour
         *
         * See setCollisionBehaviour() for all different types
         *
         * @return int
         */
        int getBehaviour(  ) const;

        /**
         * @brief set collision threshold
         *
         * Particles inside this distance range to the surface will collide.
         * For collision based on density this is a probability multiplier
         *
         * @param threshold collision threshold value
         *
         * @return void
         */
        void setCollisionThreshold( float threshold=0 );

        /**
         * @brief get collision threshold
         *
         * @return float
         */
        float getCollisionThreshold(  );

        /**
         * @brief set collision offset
         *
         * For surface base colliders, SDF and polygons, this is and offset
         * for the closest surface point
         *
         * @param offset collision offset value
         *
         * @return void
         */
        void setCollisionOffset( float offset=0 );

        /**
         * @brief get collision offset
         *
         * @return float
         */
        float getCollisionOffset(  );

        /**
         * @brief set collision roughness
         *
         * Collision roughness is a way to simulate an irregular collision
         * surface adding some angular variance to tangent velocity after
         * collision.
         *
         * @param roughness collision roughness value
         *
         * @return void
         */
        void setCollisionRoughness( float roughness=0 );

        /**
         * @brief get collision roughness
         *
         * @return float
         */
        float getCollisionRoughness(  );

        /**
         * @brief set collision bounciness
         *
         * @param bounciness collision bounciness value
         *
         * @return void
         */
        void setCollisionBounciness( float bounciness=0.9 );

        /**
         * @brief get collision bounciness
         *
         * @return float
         */
        float getCollisionBounciness(  );

        /**
         * @brief set collision friction
         *
         * @param friction collision friction value
         *
         * @return void
         */
        void setCollisionFriction( float friction=0 );

        /**
         * @brief get collision friction
         *
         * @return float
         */
        float getCollisionFriction(  );

        /**
         * @brief set SOP node with the geo used by  the field
         *
         * It is bot mandatory to set the source SOP node, but it is useful
         * if we can for example allow the field to refresh it geo.
         * It is also possible to update field geo using bind()
         *
         * @return void
         */
        void setSOPNode( SOP_Node *sopnode );

        /**
         * @brief return SOP node with the geo used by the field
         *
         * @return Const SOP_Node pointer
         */
        SOP_Node* getSOPNode(  ) const;

        /**
         * @brief set field group
         *
         * If a field group  is set, the field will try to use it as
         * the only prims for the field 
         * *
         * @return void
         */
        void setFieldGroup( const char *grpname );

        /**
         * @brief return field group
         *
         * @return field group, empty if there is no group.
         */
        const char* getFieldGroup(  ) const;

        /**
         * @brief set velocity field group
         *
         * If a velocity field group is set, the field will try to use it as
         * the only prims for the velocity grid.
         * *
         * @return void
         */
        void setFieldVelGroup( const char *grpname );

        /**
         * @brief return field velocity group
         *
         * @return group, empty if there is no group.
         */
        const char* getFieldVelGroup(  ) const;

        /**
         * @brief set scale for fields effect
         *
         * This can be used to scale any field effect, like collision
         * velocity, velocity fields or force fields.
         * It is used by several fields.
         * 
         * @return void
         */
        void setFieldScale( const float scale );

        /**
         * @brief return scale for fields.
         *
         * @return scale
         */
        float getFieldScale(  ) const;

        /**
         * @brief set directional for fields
         *
         * The directional component of the field can be used to add velocity or
         * force , depending of the field.
         * 
         * @return void
         */
        void setFieldDirection( const UT_Vector3& dir )
        {
            m_field_dir = dir;
        }

        /**
         * @brief return direction for vector fields.
         *
         * @return direction
         */
        const UT_Vector3& getFieldDirection(  ) const
        {
            return m_field_dir;
        }

        /**
         * @brief set what to affect: velocities or forces
         *
         * Some fields can choose how to affect motion:
         * 0 - Forces
         * 1 - Velocity
         * 
         * @return void
         */
        void setFieldAdvectType( const short type )
        {
            m_field_advect_type = type;
        }

        /**
         * @brief return field advection type
         *
         * @return apply to
         */
        short getFieldAdvectType(  ) const
        {
            return m_field_advect_type;
        }

        /**
         * @brief set when to apply field, when particle is inside, outside or
         * both
         *
         * For fields defined by a closed surface, SDF, polygons, etc ....
         * When to apply the field, for particles:
         * 0 - Inside
         * 1 - Outside
         * 2 - Both
         * 
         * @return void
         */
        void setFieldApply( const short apply )
        {
            m_field_apply = apply;
        }

        /**
         * @brief return field apply setting
         *
         * @return apply to
         */
        short getFieldApply(  ) const
        {
            return m_field_apply;
        }

        /**
         * @brief set whether or not field is scale by distance to surface
         *
         * For fields defined by a closed surface, SDF, polygons, etc ....
         * When to scale effect based on distance to surface
         * 
         * @return void
         */
        void setFieldScaleByDist( const bool dodist )
        {
            m_field_do_dist_scale = dodist;
        }

        /**
         * @brief return whether or not field is scaled by distance
         *
         * @return true or false
         */
        bool getFieldScaleByDist(  ) const
        {
            return m_field_do_dist_scale;
        }

        /**
         * @brief Maximum distance for scale by distance
         *
         * For fields defined by a closed surface, SDF, polygons, etc ....
         * When scale by distance is set, this is the maximum distance for the
         * ramp
         * 
         * @return void
         */
        void setFieldMaxDist( const float dist )
        {
            m_field_max_dist = dist;
        }

        /**
         * @brief return maximum distance for scale by distance
         *
         * @return max distance
         */
        float getFieldMaxDist(  ) const
        {
            return m_field_max_dist;
        }

        /**
         * @brief Ramp for scale by distance
         *
         * For fields defined by a closed surface, SDF, polygons, etc ....
         * When scale by distance is set, this is the ramp to remap field effect
         * based on maximum distance
         * 
         * @return void
         */
        void setFieldDistRamp( const UT_Ramp* ramp )
        {
            m_field_dist_ramp = ramp;
        }

        /**
         * @brief return ramp for scale by distance
         *
         * @return ramp
         */
        const UT_Ramp* getFieldDistRamp(  ) const
        {
            return m_field_dist_ramp;
        }

        /**
         * @brief refresh field detail from SOP Node
         *
         * Use reference to SOP node with Field geometry to update internal
         * geometry.
         * This function will cook the SOP Node, so it can be potentially
         * expensive.
         * By default context time will be the end of the sample.
         * Is it possible to load the gdp at the start of current sample to
         * get accurate collisions.
         * The previous sample can also be loaded for accurate collisions with polygons.
         *
         * @param context current evaluation context, at the end of current
         * sample .
         * @param needAuxGdp whether or not an auxiliary gdp is needed.
         * @param auxContext1 needed if needAuxGdp is set. Context, time
         * to sample gdp at start of the sample.
         * @param auxContext2 needed if needAuxGdp is set. Context, time
         * to get gdp at previous sample. Only used for polygons colliders
         *
         * @return bool
         */
        bool refreshGdpFromSOP( const OP_Context &context, bool needAuxGdp=false, 
                const OP_Context *auxContext1=0, const OP_Context *auxContext2=0 );

        /**
         * @brief refresh field auxiliary detail from SOP Node at a certain
         * context
         *
         * Lighter version of refreshGdpFromSOP() to update auxiliary field
         * geometry
         *
         * @param context current evaluation context, time .
         *
         * @return bool
         */
        bool refreshGdpAux1FromSOP( const OP_Context &context );

        /**
         * @brief refresh secundary auxiliary field detail from SOP Node at a certain
         * context
         *
         * Lighter version of refreshGdpFromSOP() to update auxiliary field
         * geometry
         *
         * @param context current evaluation context, time .
         *
         * @return bool
         */
        bool refreshGdpAux2FromSOP( const OP_Context &context );

        /**
         * @brief Solve collisions position
         *
         * Check collision of particle with this field and modify position
         * according.
         * Assume collision has been detected, then this function tries to
         * move point out of the collision surface.
         * This function can only move point on colliders that defines a
         * surface, like SDF and polygons.
         * For other types of colliders position won't be affected.
         *
         * @param pos current particle position
         * @param volgrad volume gradient for volume colliders. It is
         * supposed to be normalised.
         * @param volsample sample into colliders volume.
         *
         * @return void
         */
        void solveCollisionPos ( UT_Vector3 &pos, const UT_Vector3 volgrad, float volsample=0 );

        /**
         * @brief Solve generic field
         *
         * Wrapper around different field solve functions
         *
         * @param properties particle properties
         *
         * @return true or false depending of the effect of the field
         */
        bool solveField( ParticleProperties &properties );

        /**
         * @brief Solve collisions with this field
         *
         * Check collision of particle with this field and modify properties
         * according.
         * If this field is not a collision type then just return false.
         * If collision has happened update velocity according and fix
         * particle position.
         * This function updates pos and vel from the particle properties
         *
         * @param properties particle properties
         *
         * @return true if collision has happened
         */
        bool solveFieldCollision ( ParticleProperties &properties );

        /**
         * @brief Solve force field
         *
         * Get a force from the field geo and modify particle's force
         *
         * @param properties particle properties
         *
         * @return true if force is calculated correctly.
         */
        bool solveForceField( ParticleProperties &properties );

        /**
         * @brief Solve advect field
         *
         * Get a velocity from the field geo and modify particle's velocity
         *
         * @param properties particle properties
         *
         * @return true if velocity is calculated correctly.
         */
        bool solveAdvectField( ParticleProperties &properties );

        /**
         * @brief Solve drag field
         *
         * Sample field to apply a drag force against particle movement.
         * The base drag is the field scale. If the field uses volume density of
         * uses a drag attribute then both are multiplied.
         * A Volume FOG field will use density as drag, and SDF will apply field
         * scale and use the surface to select particles to apply that drag.
         * Point clouds applies the drag attribute time the field scale,
         * metaballs uses drag attribute from mballs and polygons drag attribute
         * and check if particle is inside/outside polygon.
         *
         * @param properties particle properties
         *
         * @return true if drag is calculated correctly.
         */
        bool solveDragField( ParticleProperties &properties );

        /**
         * @brief Solve kill field
         *
         * Sample field to know whether or not mark the particle as death
         * A Volume FOG field will use density as probability, and SDF will
         * detect if particle is insise/outdise to mark it.
         * Point clouds uses kill attribute as probability.
         * Metaballs uses kill attribute as probability or density.
         * Polygons detect if particle is inside/outside t omark particles. Can
         * use kill attribute as probability.
         * Scale field is used to scale probability.
         *
         * @param properties particle properties
         *
         * @return true if drag is calculated correctly.
         */
        bool solveKillField( ParticleProperties &properties );

        /**
         * @brief Solve density field
         *
         * Sample fields to get a density gradient and modify force or velocity.
         * Can use fog volumes or metaballs
         * @param properties particle properties
         *
         * @return true if drag is calculated correctly.
         */
        bool solveDensityField( ParticleProperties &properties );

        /**
         * @brief String with field type name
         *
         * @return String with field name
         */
        UT_String fieldTypeName ( );

        /**
         * @brief Field info for outliner
         *
         * Gather information from field internal data and creates a string
         * ready for the outliner
         *
         * @param indent number of indent spaces to prefix to all statements
         *
         * @return String with field information
         */
        UT_String fieldOutliner ( int indent=0 );

        /**
         * @brief get field geo bounding box 
         *
         * @return const UT_BoundingBox&
         */
        const UT_BoundingBox& getBBox (  ) const;

        /**
         * @brief Get bbox from field geo
         *
         * @param bbox where to save the bbox info
         *
         * @return bool
         */
        bool getBBox ( UT_BoundingBox &bbox );

        /**
         * @brief get auxiliar geo bounding box 
         *
         * @return const UT_BoundingBox&
         */
        const UT_BoundingBox& getBBox2 (  ) const;

        /**
         * @brief get field detail
         *
         * @return const UT_BoundingBox&
         */
        const GU_Detail* getDetail (  ) const { return m_pgdp; }

        /**
         * @brief set simulation time increment for field
         *
         * Fields needs to know what is the time increment to sample accurate
         * data at subsamples.
         * By default is 0, which means no subsample data will be sampled, if
         * field is accurate then this needs to be set to simulation increment
         * time.
         *
         * @return void
         */
        void setTimeIncrement ( const double tinc  ) { m_tinc = tinc; }

        /**
         * @brief Look at field settings to know if it needs an auxiliary
         * geometry
         *
         * At the  moment this is only used by collision fields for some
         * special cases, basically polygons collisions.
         * Usually the auxiliary geo is the field detail sampled at a
         * different time, it is used when more accurate calculations are
         * needed or just because the field logic needs two geometries to
         * work out the field result.
         *
         * @return bool, true if another geometry is needed.
         */
        bool isAuxiliaryGeoNeeded() const;

        /**
         * @brief Look at field settings to know if it needs a secondary 
         * auxiliary geometry
         *
         * At the  moment this is only used by collision fields for some
         * special cases, basically polygons collisions.
         * Usually the auxiliary geo is the field detail sampled at a
         * different time, it is used when more accurate calculations are
         * needed or just because the field logic needs three geometries to
         * work out the field result.
         *
         * @return bool, true if another geometry is needed.
         */
        bool isSecondayAuxiliaryGeoNeeded() const;

        /**
         * @brief Release field resources for sample
         *
         * Release all resources for field not needed for next samples
         *
         * @param sample current frame sample ( subsample )
         * @param force force release time non dependent resources
         *
         * @return bool
         */
        bool releaseField ( const unsigned sample=0, const bool force=false );




    private:


        /**
         * @var m_pgdp_hnd
         * Field detail handle
         */
        GU_ConstDetailHandle m_pgdp_hnd;

        /**
         * @var m_pgdp
         * Field detail
         */
        const   GU_Detail *m_pgdp;

        /**
         * @var m_pgdp_aux1_hnd
         * Auxiliary field detail handle
         */
        GU_ConstDetailHandle m_pgdp_aux1_hnd;

        /**
         * @var m_pgdp_aux1
         * Auxiliary field detail
         */
        const   GU_Detail *m_pgdp_aux1;

        /**
         * @var m_pgdp_aux2_hnd
         * Second auxiliary field detail handle
         */
        GU_ConstDetailHandle m_pgdp_aux2_hnd;

        /**
         * @var m_pgdp_aux2
         * Second auxiliary field detail
         */
        const   GU_Detail *m_pgdp_aux2;

        /**
         * @var m_is_aux_same_topo
         * Flag to know if auxiliary detail has same topology as primary
         */
        bool    m_is_aux_same_topo;

        /**
         * @var m_prim_type
         * First detail primitive geometry type
         */
        int     m_prim_type;

        /**
         * @var m_geo_type
         * Field geometry type
         */
        GeoType m_geo_type;

        /**
         * @var m_type
         * Field type
         */
        Type    m_type;

        /**
         * @var m_overalltype
         * Field overall type
         */
        OverallType    m_overalltype;

        /**
         * @var m_tinc
         * Simulation time increment. secsPerSample / substeps
         */
        double  m_tinc; 

        /**
         * @var m_substeps
         * Simulation step samples or substeps. Needed to know when fields
         * needs to update geometry.
         */
        uint  m_substeps; 

        /**
         * @var m_isvalid
         * Whether or not field has been correctly validated
         */
        bool    m_isvalid;

        /**
         * @var m_isTimeDep
         * Whether detail used by field is time dependent.
         * This is used to force details updated when needed
         */
        bool    m_isTimeDep;

        /**
         * @var m_seed
         * Seed for any random calculation
         */
        unsigned    m_seed;
        /**
         * @var m_goalvel
         * Minimum velocity for particle after field has done it's job
         */
        float    m_goalvel;
        /**
         * @var m_enable
         * Whether or not the field is enabled, is in use in the sim
         */
        bool    m_enable;
        /**
         * @var m_accurate
         * Does this field requires accurate subsample geometry
         */
        bool    m_accurate;
        /**
         * @var m_invert
         * Invert fields values
         */
        bool    m_invert;
        /**
         * @var m_behaviour
         * Field behaviour
         */
        int    m_behaviour;
        /**
         * @var m_col_threshold
         * Collisions threshold
         */
        float    m_col_threshold;
        /**
         * @var m_col_offset
         * Collisions offset
         */
        float    m_col_offset;
        /**
         * @var m_col_roughness
         * Collisions roughness
         */
        float    m_col_roughness;
        /**
         * @var m_col_bounciness
         * Collisions bounciness
         */
        float    m_col_bounciness;
        /**
         * @var m_col_friction
         * Collisions friction
         */
        float    m_col_friction;
        /**
            * @var m_threshold_prob
            * Threshold collision probability
         */
        static const float m_threshold_prob;
        /**
            * @var m_sopnode
            * SOP node with the geo used for the field
         */
        SOP_Node *m_sopnode;

        /**
            * @var m_nthreads
            * Number of threads used by the particle system.
            * Needed to create non shared data for field evaluation, and avoid
            * problems when evaluating filed in multithreading
         */
        uint m_nthreads;

        /**
            * @var m_fieldgrp
            * Primitive group to use for the field
         */
        UT_String m_fieldgrp;
        
        /**
            * @var m_fieldvelgrp
            * Primitive group to use for the field velocity
         */
        UT_String m_fieldvelgrp;

        /**
            * @var m_mean_vol_prim
            * Important, mean, volume primitive for this field.
            *
            * For scalar fields this will be the primitive to be used, so this
            * will be the density primitive, or  the collision.
         */
        const GEO_Primitive *m_mean_vol_prim;
        /**
            * @var m_mean_vector_vol_prims
            * Important, mean, volume vector primitives for this field.
            *
            * This is the mean volumes for vector fields, like vel or force.
            * For scalar fields liek density or collision this could be an
            * optional velocity field.
         */
        const GEO_Primitive *m_mean_vector_vol_prims[3];
        /**
            * @var m_mean_vol_is_vdb
            * Whether or not the mean volume is a VDB
         */
        bool m_mean_vol_is_vdb;
        /**
            * @var m_mean_vector_vol_is_vdb
            * Whether or not the mean vector volume is a VDB
         */
        bool m_mean_vector_vol_is_vdb;
        /**
            * @var m_has_vector_vols
            * Has field has vector volumes, like vel or force
         */
        bool m_has_vector_vols;

        /**
            * @var m_mballs
            * Metaballs blending tree, expression, used to operate onto fields
            * defined by metaballs.
         */
        GEO_MetaExpression m_mballs;

        /**
            * @var m_mballs_expr
            * Metaballs expression used to calculates metaballs density fields
         */
        TS_MetaExpressionPtr m_mballs_expr;

        /**
            * @var m_intersect
            * Intersects structures for collision detection with surfaces
         */
        GU_RayIntersect *m_intersect;

        /**
            * @var m_intersect2
            * Intersects structures for collision detection with auxiliary surfaces
         */
        GU_RayIntersect *m_intersect2;

        /**
            * @var m_intersect3
            * Intersects structures for collision detection with secondary auxiliary surfaces
         */
        GU_RayIntersect *m_intersect3;

        /**
            * @var m_point_tree
            * Point tree used to speed up lookups for points, basically create
            * KDTrees for point clouds.
         */
        GEO_PointTree m_point_tree;

        /**
            * @var m_v_hnd
            * Velocity attribute handler
         */
        GA_ROHandleV3 m_v_hnd;

        /**
            * @var m_has_v
            * Whether or not field has velocity attribute v
         */
        bool m_has_v;

        /**
            * @var m_has_N
            * Whether or not field has normal attribute N
         */
        bool m_has_N;

        /**
            * @var m_v_ref
            * Velocity attribute reference
         */
        GA_ROAttributeRef m_v_ref;

        /**
            * @var m_N_hnd
            * Normal attribute handler
         */
        GA_ROHandleV3 m_N_hnd;

        /**
            * @var m_N_ref
            * Normal attribute reference
         */
        GA_ROAttributeRef m_N_ref;

        /**
            * @var m_v_hnd
            * Velocity attribute handler
         */
        GA_ROHandleV3 m_v2_hnd;

        /**
            * @var m_v_ref
            * Velocity attribute reference
         */
        GA_ROAttributeRef m_v2_ref;

        /**
            * @var m_N_hnd
            * Normal attribute handler
         */
        GA_ROHandleV3 m_N2_hnd;

        /**
            * @var m_N_ref
            * Normal attribute reference
         */
        GA_ROAttributeRef m_N2_ref;

        /**
            * @var m_force_ref
            * Force attribute reference
         */
        GA_ROAttributeRef m_force_ref;

        /**
            * @var m_force_hnd
            * Force attribute handler
         */
        GA_ROHandleV3 m_force_hnd;

        /**
            * @var m_drag_hnd
            * Drag attribute handler
         */
        GA_ROHandleF m_drag_hnd;

        /**
            * @var m_drag_ref
            * Drag attribute reference
         */
        GA_ROAttributeRef m_drag_ref;

        /**
            * @var m_kill_hnd
            * Kill attribute handler
         */
        GA_ROHandleF m_kill_hnd;

        /**
            * @var m_kill_ref
            * Kill attribute reference
         */
        GA_ROAttributeRef m_kill_ref;

        /**
            * @var m_force_field_invert
            * Force field values invert. 
            *
            * Some fields, like SDF for DOPs are inverted by default.
            * At the moment only SDF volumes named collision are inverted
         */
        bool m_force_field_invert;

        /**
            * @var m_bbox
            * Field bounding box for collision geo
         */
        UT_BoundingBox m_bbox;

        /**
            * @var m_bbox2
            * Field bounding box for auxiliary geo
         */
        UT_BoundingBox m_bbox2;

        /**
            * @var m_field_scale
            * Generic scale for fields, this can be used to scale
            * velocities, forces, etc ...
         */
        float m_field_scale;

        /**
            * @var m_field_dir
            * Generic directional component for fields, this can be used to add
            * velocity or force depending of the field type.
         */
        UT_Vector3 m_field_dir;

        /**
            * @var m_field_advect_type
            * Whether to affect forces or velocity
         */
        short m_field_advect_type;

        /**
            * @var m_field_apply
            * Whether or not apply the field for particles inside, outside or
            * both
         */
        short m_field_apply;

        /**
            * @var m_field_do_dist_scale
            * Whether or not scale field by distance to surface
         */
        bool m_field_do_dist_scale;

        /**
            * @var m_field_max_dist
            * Max distance for scale by distance
         */
        float m_field_max_dist;

        /**
            * @var m_field_dist_ramp
            * Ramp for distance scale
         */
        const UT_Ramp* m_field_dist_ramp;

        /**
            * @brief get field collision volume primitive
            *
            * Looking into type of geometry and names guess best primitive for
            * collision.
            * It will look into names like: collision, surface
            * If none of these exists then the first volume prim in the detail
            * will be returned
            *
            * @return Pointer to primitive (GEO_Primitive) or 0
         */
        const GEO_Primitive* getCollisionVolumePrimitive(  );

        /**
            * @brief get field density volume primitive
            *
            * Looking into type of geometry and names guess best primitive for
            * density queries.
            * It will look into default names like: density
            * If none of these exists then the first volume prim in the detail
            * will be returned.
            * Alternative a name can be provided and it will be searched prior
            * any default name.
            *
            * @param alt_name alternative name to be searched before any default
            * name.
            *
            * @return Pointer to primitive (GEO_Primitive) or 0
         */
        const GEO_Primitive* getDensityVolumePrimitive( const char* alt_name=0 );

        /**
            * @brief get field velocity volumes
            *
            * Looking into type of geometry and names guess best primitive for
            * velocity queries.
            * It will look into names like: vel.[xyz] or v.[xyz]
            * If none of these exists then the first volume prim in the detail
            * will be returned if get_first_if_no_name is set, otherwise 0.
            *
            * @param prims array of 3 prims pointers, the 3 prims for the vector
            * volume field
            * @param get_first_if_no_name whether or not to return first prim if
            * there is no named primitives
            *
            * @return boolean. True if prims has some valid data
         */
        bool getVelocityVolumePrimitive( const GEO_Primitive *prims[], bool get_first_if_no_name=false  );

        /**
            * @brief get field force volumes
            *
            * Looking into type of geometry and names guess best primitive for
            * force queries.
            * It will look into names like: force.[xyz]
            * If none of these exists then the first volume prim in the detail
            * will be returned if get_first_if_no_name is set, otherwise 0.
            *
            * @param prims array of 3 prims pointers, the 3 prims for the vector
            * volume field
            * @param get_first_if_no_name whether or not to return first prim if
            * there is no named primitives
            *
            * @return boolean. True if prims has some valid data
         */
        bool getForceVolumePrimitive( const GEO_Primitive *prims[], bool get_first_if_no_name=false  );

        /**
            * @brief get mean field data
            *
            * Using the field type guess the mean volumes needed.
            * For instance for a collision field it will try to get the
            * collision volume if collision type is SDF, or the density volume
            * if it is a FOG collision.
            * For Metaballs fields it will extract the MetaExpression needed to
            * sample density an attributes.
            * For metaballs and polygons it will initialise important handler
            * for attributes used inside the field, like v.
            * This function is called every time the field updates it geometry
            *
            * @return bool
         */
        bool getFieldData(  );

        /**
            * @brief Calculate bounding box for field geo 
            *
            * Depending of the type of collider, calculates an appropiate
            * bounding box used to cull particles out of collisions tests.
            * If the collider is a volume, then it is supposed that
            * getMeanPrimitives() has been called before.
            *
            * @return void
         */
        void calculateBBox (  );

        /**
            * @brief Calculate bounding box for field auxiliary geo 
            *
            * Lighter version of calculateBBox() to update auxiliary detail
            * bbox.
            *
            * @return void
         */
        void calculateBBox2 (  );
};

#endif
