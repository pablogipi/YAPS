/**
    * @file	    YAPS_Util.cpp
    * @brief    Utility functions for YAPS
    *
    * @detail      Detailed description
    *
    * @author	    Pablo Gimenez <pablogipi@gmail.com>
    *
    * Created:	    November 21, 2014 - 17:59 PM
    *
    * Last Change: February 14, 2020 - 01:03 AM.
    *
 */

#include "YAPS_Util.h"

// HDK
#include <GEO/GEO_Detail.h>
#include <GEO/GEO_Primitive.h>
#include <GA/GA_Attribute.h>
#include <GU/GU_RayIntersect.h>
#include <GU/GU_Detail.h>

namespace YAPSUtils
{

    UT_Vector3 
        reflectVector (const UT_Vector3 &incident, const UT_Vector3 &normal)
        {
            // TODO: look if it is possible to improve this using vector math, VMath.h
            UT_Vector3 nI(incident);
            nI.normalize();
            UT_Vector3 nN(normal);
            nN.normalize();
            return nI - (2 * nN * nI.dot(nN));
        }

    void 
        solveCollisionVel( ParticleProperties &properties, const UT_Vector3 &colN, fpreal32 bounciness,
                fpreal32 friction, uint &seed, const float goalvel, const float roughness,
                const UT_Vector3 *colV) {
            //cout << "Collision normal: " << colN << endl;
            //cout << "Init vel " << vel << endl;
            properties.vel = properties.vel.length() * reflectVector(properties.vel, colN);
            if(properties.vel.length() > goalvel) {
                // Do bounciness (normal) and friction (tangential)
                UT_Vector3 vN(colN * properties.vel.dot(colN));
                bounciness = ( bounciness * 0.75 ) + ( properties.bounciness * 0.25 );
                friction = ( friction * 0.75 ) + ( properties.friction * 0.25 );
                if(roughness) {
                    UT_Matrix3 roughRot(1);
                    roughRot.rotate(const_cast<UT_Vector3&>(colN), TO_RAD(SYSfit(SYSfastRandom(seed), 0, 1, -roughness, roughness)));
                    properties.vel = (((properties.vel - vN) * roughRot) * ( 1 - friction )) + (vN * bounciness);
                }
                else
                    properties.vel = ((properties.vel - vN) * ( 1 - friction) ) + (vN * bounciness);
                // Add colission velocity (collsion object vel)
                if( colV ) {
                    vN = colN * colV->dot(colN);
                    properties.vel += ((*colV - vN) * ( 1 - friction ) ) + (vN * bounciness);
                }
            }
            //cout << "Final vel " << vel << endl;
        }

    bool 
        solveRayCollision( const UT_Vector3 &start, UT_Vector3 &dir,
                GU_RayIntersect *intersect, UT_Vector3 &colUVW, const GEO_Primitive **colPrim )
        {
            GU_RayInfo info( dir.normalize() );
            info.myIgnoreMeta = true;
            info.myMaxHits = 1;
            info.myExpandPolygon = true;
            //info.mySteps = 10;
            // Collision test
            if( intersect->sendRay( start, dir, info ) )
            {
                // Collision detected
                if( !info.myPrim )
                    return false;
                colUVW.assign( info.myU, info.myV, info.myW );
                *colPrim = info.myPrim;
                return true;
            }
            return false;
        }

    bool 
        solveRayMinPoint( const UT_Vector3 &pos, const float maxdist,
                GU_RayIntersect *intersect, UT_Vector3 &colUVW, float &dist, 
                const GEO_Primitive **colPrim )
        {
            // Get closest prim to current position
            GU_MinInfo mininfo( maxdist );
            if( intersect->minimumPoint( pos, mininfo ) )
            {
                colUVW.assign( mininfo.u1, mininfo.v1, mininfo.w1 );
                *colPrim = mininfo.prim;
                dist = mininfo.d;
                return true;
            }
            return false;
        }

    bool 
        solveRayIsInside( const UT_Vector3 &pos, GU_RayIntersect *intersect )
        {
            if( intersect->isInside( pos ) )
                return true;
            return false;
        }


    bool 
        evaluateAttribAtPrimF( float &val, const GEO_Primitive *prim, const UT_Vector3 &uvw, 
                const GA_Attribute *attrib )
        {
            if( !prim ) 
                return false;
            if( attrib->getStorageClass( ) != GA_STORECLASS_FLOAT
                    || attrib->getTupleSize( ) != 1 )
            {
                std::cout << "\tAttribute: " << attrib->getName() << std::endl;
                std::cout << "\tStorage: " <<  int(attrib->getStorageClass( )) << ", Tuple size: " << attrib->getTupleSize( )<< std::endl;
                return false;
            }

            // Get prim vertexes weights:
            UT_Array< GA_Offset > vtxlist;
            UT_FloatArray weightlist;
            prim->computeInteriorPointWeights( vtxlist, weightlist, uvw.x(), uvw.y(), uvw.z() );

            GA_ROHandleF hndl( attrib );
            switch( attrib->getOwner( ) )
            {
                case GA_ATTRIB_PRIMITIVE:
                    {
                        val = hndl.get( prim->getMapOffset(  ) );
                        break;
                    }
                case GA_ATTRIB_GLOBAL:
                    {

                        val = hndl.get( 0 );
                        break;
                    }
                case GA_ATTRIB_POINT : case GA_ATTRIB_VERTEX :
                    {
                        // Loop across prim vertexes or points and interpolate values
                        val = 0;
                        bool isVertex =  attrib->getOwner( ) == GA_ATTRIB_VERTEX;
                        //cout << "Looking into prim: " << prim->getMapIndex() << endl;
                        for( int i = 0; i < vtxlist.entries( ); i++ )
                        {
                            val += hndl.get( isVertex ? vtxlist(i) : prim->getParent( )->vertexPoint( vtxlist(i) ) ) *
                                weightlist( i );
                            //GA_Offset index = prim->getParent( )->pointIndex( prim->getParent( )->vertexPoint( vtxlist(i) ) );
                            //UT_Vector3 myVal( hndl.get( isVertex ? vtxlist(i) : prim->getParent( )->vertexPoint( vtxlist(i) ) ) );
                            //float myWeight = weightlist( i );
                            //cout << "\tPoint " << index << " has vel " << myVal << " and weight " << myWeight << endl;
                        }
                        break;
                    }
                default :
                    return false;
            }

            return true;
        }

    bool 
        evaluateAttribAtPrim( UT_Vector3 &val, const GEO_Primitive *prim, const UT_Vector3 &uvw, 
                const GA_Attribute *attrib )
        {
            //cout << "DEBUG" << endl;
            if( !prim ) 
                return false;
            //cout << "DEBUG2" << endl;
            if( attrib->getStorageClass( ) != GA_STORECLASS_FLOAT
                    || attrib->getTupleSize( ) != 3 )
            {
                std::cout << "\tAttribute: " << attrib->getName() << std::endl;
                std::cout << "\tStorage: " <<  int(attrib->getStorageClass( )) << ", Tuple size: " << attrib->getTupleSize( )<< std::endl;
                return false;
            }
            //cout << "DEBUG3" << endl;

            // Get prim vertexes weights:
            UT_Array< GA_Offset > vtxlist;
            UT_FloatArray weightlist;
            prim->computeInteriorPointWeights( vtxlist, weightlist, uvw.x(), uvw.y(), uvw.z() );

            GA_ROHandleV3 hndl( attrib );
            switch( attrib->getOwner( ) )
            {
                case GA_ATTRIB_PRIMITIVE:
                    {
                        val = hndl.get( prim->getMapOffset(  ) );
                        break;
                    }
                case GA_ATTRIB_GLOBAL:
                    {

                        val = hndl.get( 0 );
                        break;
                    }
                case GA_ATTRIB_POINT : case GA_ATTRIB_VERTEX :
                    {
                        // Loop across prim vertexes or points and interpolate values
                        val = 0;
                        bool isVertex =  attrib->getOwner( ) == GA_ATTRIB_VERTEX;
                        //cout << "Looking into prim: " << prim->getMapIndex() << endl;
                        for( int i = 0; i < vtxlist.entries( ); i++ )
                        {
                            val += hndl.get( isVertex ? vtxlist(i) : prim->getParent( )->vertexPoint( vtxlist(i) ) ) *
                                weightlist( i );
                            //GA_Offset index = prim->getParent( )->pointIndex( prim->getParent( )->vertexPoint( vtxlist(i) ) );
                            //UT_Vector3 myVal( hndl.get( isVertex ? vtxlist(i) : prim->getParent( )->vertexPoint( vtxlist(i) ) ) );
                            //float myWeight = weightlist( i );
                            //cout << "\tPoint " << index << " has vel " << myVal << " and weight " << myWeight << endl;
                        }
                        break;
                    }
                default :
                    return false;
            }

            return true;
        }


    bool 
        isSameTopology (const GU_Detail *sourceGeo, const GU_Detail *targetGeo)
        {
            bool sameTopo = sourceGeo->getNumPoints() == targetGeo->getNumPoints();
            sameTopo &= sourceGeo->getNumPrimitives() == targetGeo->getNumPrimitives();
            //cout << "Same topo?: " << sameTopo << endl;
            return sameTopo;
        }

}
