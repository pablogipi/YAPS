/**
    * @file		YAPS_Util.h
    * @brief    Utility functions for YAPS
    *
    * Created:	    November 21, 2014 - 17:58 PM
    *
    * Last Change: November 20, 2019 - 01:18 AM.
    *
 */

#ifndef __YAPS_UTIL_h__
#define __YAPS_UTIL_h__


// #####   HEADER FILE INCLUDES	    #########################################
#include <UT/UT_Vector.h>
class GEO_Primitive;
class GA_Attribute;
class GU_RayIntersect;
class GU_Detail;

#include "YAPS_Types.h"

// #####   MACROS		    #########################################
#define PI_180      0.017453293
// TODO: Pass this macro to static function
#define TO_RAD(deg) deg * PI_180      
//inline static float TO_RAD(deg)
//{
    //return deg * PI_180;
//}

// #####   DATA TYPES		    #########################################

// #####   TYPE DEFINITIONS		#####################################

// #####   VARIABLES		#############################################

// #####   FUNCTION DECLARATIONS	    #################################
namespace YAPSUtils
{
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
        * incoming properties vel, collision normals and bounciness and friction
        * values.
        * This function modifies the incoming (original) velocity.
        * Bounciness is a factor to see how much normal velocity is
        * preserved after collision.
        * In a similar way friction controls how much tangential velocity is
        * preserved.
        * If velocity magnitude is less than goalvel, bounciness and
        * friction wont be used.
        *
        * @param properties current particle properties. Properties velocity is
        * modified by this function
        * @param colN is the collision normal
        * @param bounciness is the collision material bounciness
        * @param friction is the collision material friction
        * @param goalvel velocity threshold to apply bounciness and friction
        * @param roughness simulate collision surface roughness adding a
        * random orientation variance to collisions.
        *
        * @return void
     */
    void solveCollisionVel( ParticleProperties &properties, const UT_Vector3 &colN, fpreal32 bounciness,
            fpreal32 friction, uint &seed, const float goalvel=0, const float roughness=0,
            const UT_Vector3 *colV=0);
    /**
        * @brief Do collision detection using rays intersections 
        *
        * User must provide a GU_RayIntersect object, this function just
        * abstract the use of RayIntersect for collisions detections.
        * If a collision happens, true will be retuned and information about
        * collision UVW and primitive saved in the parameters.
        *
        * @param start start position for ray
        * @param dir ray direction
        * @param intersect GU_RayIntersect instance. Used for doing the ray
        * intersection.
        * @param colUVW collision position in primitive domain.
        * @param colPrim primitive collided
        * 
        *
        * @return bool, true if a collision is detected
     */
    bool solveRayCollision( const UT_Vector3 &start, UT_Vector3 &dir,
            GU_RayIntersect *intersect, UT_Vector3 &colUVW, const GEO_Primitive **colPrim );

    /**
        * @brief Detect closest prim from a surface to a point using using rays
        *
        * User must provide a GU_RayIntersect object, this function just
        * abstract the use of RayIntersect for detecting closest primitive.
        * If a primitive is detected inside the provided range,
        * true will be retuned and information about
        * primitive UVW, squared distance to primitive and the 
        * primitive itself stored in the parameters.
        *
        * @param pos current position
        * @param maxDist maximum distance to look for primitives
        * @param intersect GU_RayIntersect instance. Used for doing all the
        * calculations.
        * @param colUVW collision position in primitive domain.
        * @param dist squared distance to primitive
        * @param colPrim primitive collided
        * 
        *
        * @return bool, true if a primitive is detected
     */
    bool solveRayMinPoint( const UT_Vector3 &pos, const float maxdist,
            GU_RayIntersect *intersect, UT_Vector3 &colUVW, float &dist, 
            const GEO_Primitive **colPrim );

    /**
        * @brief Resolved whether or not a point is inside an object using rays.
        *
        * User must provide a GU_RayIntersect object, this function just
        * abstract the use of RayIntersect for detecting if point position is
        * inside.
        * If point is inside, true will be returned.
        *
        * @param pos current position
        * @param intersect GU_RayIntersect instance. Used for doing all the
        * calculations.
        *
        * @return bool, true if point is inside
     */
    bool solveRayIsInside( const UT_Vector3 &pos, GU_RayIntersect *intersect );

    /**
        * @brief Evaluate a float attribute inside a primitive.
        *
        * Interpolate a point or vertex attribute across all points/vertexes
        * in the primitive.
        * If the attribute is a primitive or detail the value for the prim or
        * object will be returned.
        *
        * @param val final attribute value
        * @param prim primitive to evaluate
        * @param uvw position inside primitive domaim.
        * @param attrib attribute to evaluate
        *
        * @return true is attribute could be evaluated correctly.
     */
    bool evaluateAttribAtPrimF( float &val, const GEO_Primitive *prim, const UT_Vector3 &uvw, 
            const GA_Attribute *attrib );

    /**
        * @brief Evaluate a vector attribute inside a primitive.
        *
        * Interpolate a point or vertex attribute across all points/vertexes
        * in the primitive.
        * If the attribute is a primitive or detail the value for the prim or
        * object will be returned.
        *
        * @param val final attribute value
        * @param prim primitive to evaluate
        * @param uvw position inside primitive domaim.
        * @param attrib attribute to evaluate
        *
        * @return true is attribute could be evaluated correctly.
     */
    bool evaluateAttribAtPrim( UT_Vector3 &val, const GEO_Primitive *prim, const UT_Vector3 &uvw, 
            const GA_Attribute *attrib );


    /**
        * @brief Check if two details has the same topology
        *
        * By same topology at the moment we mean:
        * - Same number of points
        * - Same number of prims
        *
        * @param sourceGeo source detail
        * @param targetGeo reference detail
        *
        * @return true if both details has the same topology
     */
    bool isSameTopology (const GU_Detail *sourceGeo, const GU_Detail *targetGeo);
}
#endif
