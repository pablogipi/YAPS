/**
    * @file	    YAPS_Field.cpp
    * @brief       Class to represent simulation fields
    *
    * @detail      Fields are use to affect particles, define volumes
    * that can do different things on the particle behaviour, from collisions,
    * to advect or force fields, etc ...
    * This class tries to abstract the use of fields and make it easier to
    * integrate them into the solver.

    *
    * @author	    Pablo Gimenez <pablogipi@gmail.com>
    *
    * Created:	    November 06, 2014 - 11:04 AM
    *
    * Last Change: July 08, 2016 - 18:54 PM.
    *
 */


// HDK
#include <GU/GU_Detail.h>
#include <GU/GU_PrimVolume.h>
#include <GU/GU_PrimVDB.h>
#include <GU/GU_PrimMetaBall.h>
#include <GU/GU_PrimPoly.h>
#include <GU/GU_RayIntersect.h>

#include <GA/GA_Stat.h>

#include <GEO/GEO_MetaExpr.h>

#include <TS/TS_Expression.h>

#include <UT/UT_String.h>
#include <UT/UT_Thread.h>
#include <UT/UT_Version.h>

#include <SOP/SOP_Node.h>

#include "YAPS_Field.h"
#include "YAPS_Util.h"


const float Field::m_threshold_prob = 0.25;


GeoType
Field::getGeoType(const GU_Detail *mygdp, int type_hint)
{
    if( !mygdp )
        return GeoType::GEO_NOT_SUPPORTED;
    if( mygdp->getNumPoints() == 0 )
        return GeoType::GEO_NOT_SUPPORTED;

    // Just points is assume to be a point cloud
    if( mygdp->getNumPrimitives() == 0 )
        return GeoType::PTC;

    const GEO_Primitive *prim = mygdp->getGEOPrimitive(mygdp->primitiveOffset(0));
    if ( !prim )
        return GeoType::GEO_NOT_SUPPORTED;

    const int type = prim->getTypeId().get();


    switch( type_hint )
    {
        case 0:
            {
                // Autodetect
                // Has Volumes
                if ( type == GA_PRIMVOLUME )
                {
                    GU_PrimVolume *volume = ( GU_PrimVolume* ) prim;
                    if ( volume->isSDF( ) )
                        return GeoType::SDF;
                    GA_ROHandleS name(mygdp->findPrimitiveAttribute("name"));
                    if(name.isValid())
                    {
                        UT_String vol_name(name.get(volume->getMapOffset()));
                        if (vol_name.isstring())
                        {
                            if(vol_name == "collision" || vol_name == "surface")
                            {
                                return GeoType::SDF;
                            }
                            else
                                return GeoType::FOG;
                        }
                    }
                    return GeoType::FOG;

                }
                else if ( type == GA_PRIMVDB )
                {
                    GU_PrimVDB *vdb = ( GU_PrimVDB* ) prim;
                    if ( vdb->isSDF( ) )
                        return GeoType::SDF;
                    if( vdb->getTupleSize( ) > 1 )
                        return GeoType::FOG;
                    GA_ROHandleS name(mygdp->findPrimitiveAttribute("name"));
                    if(name.isValid())
                    {
                        UT_String vol_name(name.get(vdb->getMapOffset()));
                        if (vol_name.isstring())
                        {
                            if(vol_name == "collision" || vol_name == "surface")
                            {
                                return GeoType::SDF;
                            }
                            else
                                return GeoType::FOG;
                        }
                    }
                    return GeoType::FOG;

                }
                // Has Metaballs
                else if ( type == GA_PRIMMETABALL )
                {
                    //GU_PrimMetaBall *meta = ( GU_PrimMetaBall* ) prim;
                    return GeoType::META;

                }
                // Has Polys
                else if ( type == GA_PRIMPOLY || type == GA_PRIMPOLYSOUP || type == GA_PRIMNURBSURF || type == GA_PRIMSPHERE)
                //else if ( type == GA_PRIMPOLY )
                {
                    return GeoType::POLY;
                }
                // Has Particles
                else if ( type == GA_PRIMPART )
                {
                    return GeoType::PTC;

                }

                // Unknown
                else
                    return GeoType::GEO_NOT_SUPPORTED;

                break;
            }
        case 1: case 2:
            {
                // Volumes
                if( !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMVOLUME ) )
                        && !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMVDB ) ) )
                    return GeoType::GEO_NOT_SUPPORTED;
                else if( type_hint == 1 )
                    return GeoType::SDF;
                else if( type_hint == 2 )
                    return GeoType::FOG;

                break;
            }
        case 3:
            {
                // Metaballs
                if( !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMMETABALL ) ) )
                    return GeoType::GEO_NOT_SUPPORTED;
                else
                    return GeoType::META;

                break;
            }
        case 4:
            {
                // Polygons, surfaces or prims
                if( !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMPOLY ) )
                        && !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMPOLYSOUP ) )
                        && !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMNURBSURF ) )
                        && !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMSPHERE ) )
                        )
                    return GeoType::GEO_NOT_SUPPORTED;
                else
                    return GeoType::POLY;

                break;
            }
        case 5:
            {
                // XXX: is point cloud hint 5????
                // Point cloud
                if( mygdp->getNumPrimitives() > 0 && !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMPART ) ) )
                    return GeoType::GEO_NOT_SUPPORTED;
                else
                    return GeoType::PTC;

                break;
            }
        default:
            return GeoType::GEO_NOT_SUPPORTED;

    }


    // Just in case, return not supported
    return GeoType::GEO_NOT_SUPPORTED;
}

Type
Field::guessFieldType( const GU_Detail *mygdp )
{
    if( !mygdp )
        return Type::FIELD_NOT_SUPPORTED;
    if( mygdp->getNumPoints() == 0 )
        return Type::FIELD_NOT_SUPPORTED;

    // If there is no prims, we have a point cloud and assume is force field
    if( mygdp->getNumPrimitives() == 0 )
        return Type::FORCE;

    const GEO_Primitive *prim = mygdp->getGEOPrimitive(mygdp->primitiveOffset(0));
    if ( !prim )
        return Type::FIELD_NOT_SUPPORTED;

    const int primtype = prim->getTypeId().get();

    const GeoType type  = getGeoType( mygdp );
    if( type == GeoType::GEO_NOT_SUPPORTED )
        return Type::FIELD_NOT_SUPPORTED;


    if ( type ==  GeoType::SDF)
    {
        return Type::COLLISION;
    }
    else if ( type == GeoType::FOG )
    {
        if ( primtype == GA_PRIMVOLUME )
        {
            GU_PrimVolume *volume = ( GU_PrimVolume* ) prim;
            if ( volume->isSDF( ) )
                return Type::COLLISION;
            GA_ROHandleS name(mygdp->findPrimitiveAttribute("name"));
            if(name.isValid())
            {
                UT_String vol_name(name.get(volume->getMapOffset()));
                if (vol_name.isstring())
                {
                    if(vol_name == "v.x" || vol_name == "vel.x")
                    {
                        return Type::ADVECT;
                    }
                    else if(vol_name == "force.x")
                    {
                        return Type::FORCE;
                    }
                    else
                        return Type::DENSITY;
                }
            }
            return Type::DENSITY;

        }
        else if ( primtype == GA_PRIMVDB )
        {
            GU_PrimVDB *vdb = ( GU_PrimVDB* ) prim;
            if ( vdb->isSDF( ) )
                return Type::COLLISION;
            GA_ROHandleS name(mygdp->findPrimitiveAttribute("name"));
            if(name.isValid())
            {
                UT_String vol_name(name.get(vdb->getMapOffset()));
                if (vol_name.isstring())
                {
                    if(vol_name == "v.x" || vol_name == "vel.x" || vol_name == "vel")
                    {
                        return Type::ADVECT;
                    }
                    else if(vol_name == "force.x" || vol_name == "force")
                    {
                        return Type::FORCE;
                    }
                    else
                        return Type::DENSITY;
                }
            }
            return Type::DENSITY;

        }
    }
    else if ( type == GeoType::META || type == GeoType::PTC)
    {
        // Metaballs and point cloud fields by default are considered force fields
        return Type::FORCE;
    }
    else if ( type == GeoType::POLY )
    {
        // Polygons by default are considered collision fields
        return Type::COLLISION;
    }

    return Type::FIELD_NOT_SUPPORTED;
}

Field::Field( int substeps, double tinc )
: m_pgdp( 0 ), m_pgdp_aux1( 0 ), m_pgdp_aux2( 0 ), m_type( Type::FIELD_NOT_SUPPORTED ), 
    m_sopnode( 0 ), m_mean_vol_prim( 0 ), m_hasvel_vols( false ), m_force_field_invert(false), 
    m_mballs_expr( 0 ), m_has_v( false ), m_intersect( 0 ), m_intersect2( 0 ), m_intersect3( 0 ), 
    m_fieldgrp( 0 ), m_fieldvelgrp( 0 ), m_field_scale( 1 ), m_isvalid( false ), 
    m_isTimeDep( false ), m_is_aux_same_topo( false ), 
    m_pgdp_hnd( GU_ConstDetailHandle() ), m_pgdp_aux1_hnd( GU_ConstDetailHandle() ), 
    m_pgdp_aux2_hnd( GU_ConstDetailHandle() ), m_tinc( tinc ), m_substeps( substeps )
{
    m_mean_vector_vol_prims[0] = m_mean_vector_vol_prims[1] = m_mean_vector_vol_prims[2] = 0;

}



Field::Field(GU_ConstDetailHandle gdpHnd, Type field_type, int type_hint,
                const char* primgrp, const char* primvelgrp, int substeps, double tinc)
: m_pgdp( 0 ), m_pgdp_aux1( 0 ), m_pgdp_aux2( 0 ), m_type(field_type), m_sopnode( 0 ),
    m_mean_vol_prim( 0 ), m_hasvel_vols(false), m_force_field_invert(false), 
    m_mballs_expr( 0 ), m_has_v( false ), m_intersect( 0 ), m_intersect2( 0 ), m_intersect3( 0 ), 
    m_fieldgrp( 0 ), m_fieldvelgrp( 0 ), m_field_scale( 1 ), m_isvalid( false ), 
    m_isTimeDep( false ), m_is_aux_same_topo( false ), 
    m_pgdp_hnd( gdpHnd ), m_pgdp_aux1_hnd( GU_ConstDetailHandle() ),
    m_pgdp_aux2_hnd( GU_ConstDetailHandle() ), m_tinc( tinc ), m_substeps( substeps )
{
    m_mean_vector_vol_prims[0] = m_mean_vector_vol_prims[1] = m_mean_vector_vol_prims[2] = 0;
    if( !m_pgdp_hnd.isValid( ) )
    {
        m_type = Type::FIELD_NOT_SUPPORTED;
        return;
    }
    m_pgdp_hnd.addPreserveRequest();
    m_pgdp = m_pgdp_hnd.readLock();
    if( !m_pgdp )
    {
        m_pgdp_hnd.unlock( m_pgdp );
        m_pgdp_hnd.removePreserveRequest();
        m_pgdp_hnd = GU_ConstDetailHandle();
        m_type = Type::FIELD_NOT_SUPPORTED;
        return ;
    }

    if( m_pgdp->getNumPoints() == 0 )
    {
        m_type = Type::FIELD_NOT_SUPPORTED;
        return ;
    }
    if( m_pgdp->getNumPrimitives() > 0 )
    {
        const GEO_Primitive *prim = m_pgdp->getGEOPrimitive( m_pgdp->primitiveOffset( 0 ) );
        if ( !prim )
        {
            m_type = Type::FIELD_NOT_SUPPORTED;
            return ;
        }

        m_prim_type = prim->getTypeId().get();
    }
    else
        m_prim_type = GA_PRIMNONE;

    // TODO: remap type_hinto into GeoType depending of the field, generic or
    // collision, UI is different
    m_geo_type = getGeoType( m_pgdp, type_hint );

    // If user don't set type explicitly, guessed it from geo.
    if( m_type == Type::FIELD_NOT_SUPPORTED )
        m_type = guessFieldType( m_pgdp );

    // Save groups
    if( primgrp )
        setFieldGroup( primgrp );
    if( primvelgrp )
        setFieldVelGroup( primvelgrp );

    // Validate field
    if( !validateField() )
    {
        std::cout << "Field not validated" << std::endl;
        m_enable = false;
        m_type = Type::FIELD_NOT_SUPPORTED;
        m_geo_type = GeoType::GEO_NOT_SUPPORTED;
        return;
    }

    // Get field mean primitives
    if( !getFieldData() )
    {
        std::cout << "Field cant grab data" << std::endl;
        m_isvalid = false;
        m_type = Type::FIELD_NOT_SUPPORTED;
        m_geo_type = GeoType::GEO_NOT_SUPPORTED;
    }
    // Get BBox
    calculateBBox();

    std::cout << "Field detail: " << m_pgdp << std::endl;


    m_enable = true;
}

Field::~Field( )
{
    if( m_intersect )
    {
        delete m_intersect;
        m_intersect = 0;
    }
    if( m_intersect2 )
    {
        delete m_intersect2;
        m_intersect2 = 0;
    }
    if( m_intersect3 )
    {
        delete m_intersect3;
        m_intersect3 = 0;
    }
    if( m_pgdp_hnd.isValid( ) )
    {
        if( m_pgdp_hnd.getPreserveRequest() )
            m_pgdp_hnd.removePreserveRequest();
        m_pgdp_hnd.unlock( m_pgdp );
        m_pgdp_hnd = GU_ConstDetailHandle();
        m_pgdp = 0;
    }
    if( m_pgdp_aux1_hnd.isValid( ) )
    {
        if( m_pgdp_aux1_hnd.getPreserveRequest() )
            m_pgdp_aux1_hnd.removePreserveRequest();
        m_pgdp_aux1_hnd.unlock( m_pgdp_aux1 );
        m_pgdp_aux1_hnd = GU_ConstDetailHandle();
        m_pgdp_aux1 = 0;
    }
    if( m_pgdp_aux2_hnd.isValid( ) )
    {
        if( m_pgdp_aux2_hnd.getPreserveRequest() )
            m_pgdp_aux2_hnd.removePreserveRequest();
        m_pgdp_aux2_hnd.unlock( m_pgdp_aux2 );
        m_pgdp_aux2_hnd = GU_ConstDetailHandle();
        m_pgdp_aux2 = 0;
    }
}


bool
Field::validateField()
{
    m_isvalid = false;

    // If field setup failed
    std::cout << "Field type: " << int(m_type) << ", Geo type: " << int(m_geo_type) << std::endl;
    if( m_type == Type::FIELD_NOT_SUPPORTED || m_geo_type == GeoType::GEO_NOT_SUPPORTED )
        return m_isvalid;

    // Fields incompatibility
    Type guessed_type = guessFieldType(m_pgdp);
    std::cout << "Guessed field: " << int(guessed_type) << std::endl;
    if( guessed_type == Type::FIELD_NOT_SUPPORTED )
        return  m_isvalid;
    //if( guessed_type == Type::COLLISION && m_type != Type::COLLISION )
        //return m_isvalid;

    // Geo type incompatibility
    //if( m_geo_type == GeoType::META && m_type == Type::ADVECT )
        //return m_isvalid;

    //if( m_geo_type == GeoType::POLY && m_type != Type::COLLISION )
        //return m_isvalid;

    m_isvalid = true;
    return m_isvalid;
}


bool
Field::isValid() const
{
    if( !m_pgdp )
        return false;
    return m_isvalid;
}

bool 
Field::bind( const GU_Detail *newgdp )
{
    if( !newgdp )
        return false;
    m_pgdp = newgdp;

    // Validate field
    if( !validateField() )
    {
        m_enable = false;
        m_type = Type::FIELD_NOT_SUPPORTED;
        m_geo_type = GeoType::GEO_NOT_SUPPORTED;
        return false;
    }
    // Get field data
    if( !getFieldData() )
    {
        m_isvalid = false;
        m_type = Type::FIELD_NOT_SUPPORTED;
        m_geo_type = GeoType::GEO_NOT_SUPPORTED;
    }
    // Get BBox
    calculateBBox();

    return true;
}


void 
Field::setEnable( bool enable )
{
    m_enable = enable;
}

bool 
Field::isEnable(  )
{
    return m_enable;
}

void 
Field::setTimeDep( bool isTimeDep )
{
    m_isTimeDep = isTimeDep;
}

bool 
Field::isTimeDep(  )
{
    return m_isTimeDep;
}

void 
Field::setSeed( unsigned seed )
{
    m_seed = seed;
}

unsigned 
Field::getSeed(  )
{
    return m_seed;
}

void 
Field::setGoalVel( float goalvel )
{
    m_goalvel = goalvel;
}

float
Field::getGoalVel(  )
{
    return m_goalvel;
}

void 
Field::setAccurate( bool accurate )
{
    m_accurate = accurate;
}

bool 
Field::getAccurate(  )
{
    return m_accurate;
}

void 
Field::setInvert( bool invert )
{
    m_invert = invert;
}

bool 
Field::getInvert(  )
{
    return m_invert;
}

void 
Field::setBehaviour( int type )
{
    m_behaviour = type;
}

int
Field::getBehaviour(  )
{
    return m_behaviour;
}

void 
Field::setCollisionThreshold( float threshold )
{
    m_col_threshold = threshold;
}

float
Field::getCollisionThreshold(  )
{
    return m_col_threshold;
}

void 
Field::setCollisionOffset( float offset )
{
    m_col_offset = offset;
}

float
Field::getCollisionOffset(  )
{
    return m_col_offset;
}

void 
Field::setCollisionRoughness( float roughness )
{
    m_col_roughness = roughness;
}

float
Field::getCollisionRoughness(  )
{
    return m_col_roughness;
}

void 
Field::setCollisionBounciness( float bounciness )
{
    m_col_bounciness = bounciness;
}

float
Field::getCollisionBounciness(  )
{
    return m_col_bounciness;
}

void 
Field::setCollisionFriction( float friction )
{
    m_col_friction = friction;
}

float
Field::getCollisionFriction(  )
{
    return m_col_friction;
}

void 
Field::setSOPNode( SOP_Node *sopnode )
{
    m_sopnode = sopnode;
}

SOP_Node* 
Field::getSOPNode(  ) const
{
    return m_sopnode;
}

void 
Field::setFieldGroup( const char *grpname )
{
    m_fieldgrp = grpname;
    m_fieldgrp.harden();
}

const char*
Field::getFieldGroup(  ) const
{
    return m_fieldgrp.buffer();
}

void 
Field::setFieldVelGroup( const char *grpname )
{
    m_fieldvelgrp = grpname;
    m_fieldvelgrp.harden();
}

const char*
Field::getFieldVelGroup(  ) const
{
    return m_fieldvelgrp.buffer();
}

void 
Field::setFieldScale( const float scale )
{
    m_field_scale = scale;
}

float 
Field::getFieldScale(  ) const
{
    return m_field_scale;
}

bool 
Field::refreshGdpFromSOP( const OP_Context &context, bool needAuxGdp, 
                const OP_Context *auxContext1, const OP_Context *auxContext2 )
{

    // TODO: use auxContext1[12] to load needed auxiliary geo
    // change m_pgdp_next by m_pgdp_aux1, and so on

    // Load aux gdp if needed
    if( needAuxGdp && auxContext1)
    {
        //cout << "load auxiliary geo at time: " << auxContext1->getFloatFrame() << endl;
        m_pgdp_aux1_hnd = m_sopnode->getCookedGeoHandle( const_cast<OP_Context&>( *auxContext1 ) );
        if( !m_pgdp_aux1_hnd.isValid( ) )
        {
            return false;
        }
        m_pgdp_aux1_hnd.addPreserveRequest();
        m_pgdp_aux1 = m_pgdp_aux1_hnd.readLock();
        if( !m_pgdp_aux1 )
        {
            m_pgdp_aux1_hnd.unlock( m_pgdp_aux1 );
            m_pgdp_aux1_hnd.removePreserveRequest();
            m_pgdp_aux1_hnd = GU_ConstDetailHandle();
            return false;
        }
    }
    if( needAuxGdp && auxContext2)
    {
        //cout << "load secondary auxiliary geo at time: " << auxContext2->getFloatFrame() << endl;
        m_pgdp_aux2_hnd = m_sopnode->getCookedGeoHandle( const_cast<OP_Context&>( *auxContext2 ) );
        if( !m_pgdp_aux2_hnd.isValid( ) )
        {
            return false;
        }
        m_pgdp_aux2_hnd.addPreserveRequest();
        m_pgdp_aux2 = m_pgdp_aux2_hnd.readLock();
        if( !m_pgdp_aux2 )
        {
            m_pgdp_aux2_hnd.unlock( m_pgdp_aux2 );
            m_pgdp_aux2_hnd.removePreserveRequest();
            m_pgdp_aux2_hnd = GU_ConstDetailHandle();
            return false;
        }
    }

    // Cook field geo for given context
    //cout << "Load collision geo at time: " << context.getFloatFrame() << endl;
    m_pgdp_hnd = m_sopnode->getCookedGeoHandle( const_cast<OP_Context&>( context ) );
    if( !m_pgdp_hnd.isValid( ) )
    {
        return false;
    }
    m_pgdp_hnd.addPreserveRequest();
    m_pgdp = m_pgdp_hnd.readLock();
    if( !m_pgdp )
    {
        m_pgdp_hnd.unlock( m_pgdp );
        m_pgdp_hnd.removePreserveRequest();
        m_pgdp_hnd = GU_ConstDetailHandle();
        return false;
    }

    // Get field mean primitives
    if( m_pgdp )
    {
        // Validate field
        if( !validateField() )
        {
            m_enable = false;
            m_type = Type::FIELD_NOT_SUPPORTED;
            m_geo_type = GeoType::GEO_NOT_SUPPORTED;
            return false;
        }
        // Get field mean primitives
        if( !getFieldData() )
        {
            m_isvalid = false;
            m_type = Type::FIELD_NOT_SUPPORTED;
            m_geo_type = GeoType::GEO_NOT_SUPPORTED;
        }
        // Get BBox
        calculateBBox();
        if( m_pgdp_aux1 )
        {
            calculateBBox2();
            // Flag for same topo
            m_is_aux_same_topo = isSameTopology( m_pgdp, m_pgdp_aux1 );
        }
    }
    else
        return false;

    return true;
}

bool 
Field::refreshGdpAux1FromSOP( const OP_Context &context )
{
    m_pgdp_aux1_hnd = m_sopnode->getCookedGeoHandle( const_cast<OP_Context&>( context ) );
    if( !m_pgdp_aux1_hnd.isValid( ) )
    {
        return false;
    }
    m_pgdp_aux1_hnd.addPreserveRequest();
    m_pgdp_aux1 = m_pgdp_aux1_hnd.readLock();
    if( !m_pgdp_aux1 )
    {
        m_pgdp_aux1_hnd.unlock( 0 );
        m_pgdp_aux1_hnd.removePreserveRequest();
        m_pgdp_aux1_hnd = GU_ConstDetailHandle();
        return false;
    }

    calculateBBox2();

    // Flag for same topo
    m_is_aux_same_topo = isSameTopology( m_pgdp, m_pgdp_aux1 );

    return m_pgdp_aux1 != 0;
}

bool 
Field::refreshGdpAux2FromSOP( const OP_Context &context )
{
    m_pgdp_aux2_hnd = m_sopnode->getCookedGeoHandle( const_cast<OP_Context&>( context ) );
    if( !m_pgdp_aux2_hnd.isValid( ) )
    {
        return false;
    }
    m_pgdp_aux2_hnd.addPreserveRequest();
    m_pgdp_aux2 = m_pgdp_aux2_hnd.readLock();
    if( !m_pgdp_aux2 )
    {
        m_pgdp_aux2_hnd.unlock( 0 );
        m_pgdp_aux2_hnd.removePreserveRequest();
        m_pgdp_aux2_hnd = GU_ConstDetailHandle();
        return false;
    }

    calculateBBox2();

    // Flag for same topo
    m_is_aux_same_topo = isSameTopology( m_pgdp, m_pgdp_aux2 );

    return m_pgdp_aux1 != 0;
}

    const GEO_Primitive* 
Field::getCollisionVolumePrimitive(  )
{
    GEO_Primitive *prim = 0;

    if( !isValid( ) )
        return 0;
    if( m_type != Type::COLLISION )
        return 0;

    if( m_geo_type == GeoType::SDF ||  m_geo_type == GeoType::FOG )
    {
        GOP_Manager manager;
        const GA_PrimitiveGroup *fieldgrp = 0;

        if( m_fieldgrp.isstring() )
            fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp ),
                    1, 0, false, 0, true);

        GA_ROHandleS name(m_pgdp->findPrimitiveAttribute("name"));
        if(name.isValid())
        {
            GA_FOR_ALL_GROUP_PRIMITIVES( m_pgdp, fieldgrp , prim )
            {
                if( prim->getTypeId() == GA_PRIMVOLUME || prim->getTypeId() == GA_PRIMVDB ) 
                {
                    if( prim->getTypeId( ) == GA_PRIMVDB && ((GEO_PrimVDB*)prim)->getTupleSize() > 1 )
                        continue;
                    UT_String vol_name(name.get(prim->getMapOffset()));
                    if( !fieldgrp )
                    {
                        // If no group set, then use predefined names
                        if (vol_name.isstring())
                        {
                            if( vol_name == "collision" )
                            {
                                m_force_field_invert = true;
                                return prim;
                            }
                            if(  vol_name == "surface" )
                                return prim;
                        }
                    }
                    else
                    {
                        if (vol_name.isstring() &&  vol_name == "collision" )
                        {
                            m_force_field_invert = true;
                        }
                        return prim;
                    }
                }
            }
        }
        else
        {
            // Return first suitable prim
            GA_FOR_ALL_GROUP_PRIMITIVES( m_pgdp, fieldgrp , prim )
            {
                if( prim->getTypeId() == GA_PRIMVOLUME || prim->getTypeId() == GA_PRIMVDB ) 
                {
                    if( prim->getTypeId( ) == GA_PRIMVDB && ((GEO_PrimVDB*)prim)->getTupleSize() > 1 )
                        continue;

                    return prim;
                }
            }

        }
    }
    else
        return 0;

    return 0;
}

const GEO_Primitive* 
Field::getDensityVolumePrimitive(  )
{
    GEO_Primitive *prim;

    if( !isValid( ) )
        return 0;
    if( m_type != Type::COLLISION )
        return 0;

    if( m_geo_type == GeoType::SDF ||  m_geo_type == GeoType::FOG )
    {
        GOP_Manager manager;
        const GA_PrimitiveGroup *fieldgrp = 0;

        if( m_fieldgrp.isstring() )
            fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);

        GA_ROHandleS name(m_pgdp->findPrimitiveAttribute("name"));
        if(name.isValid())
        {
            GA_FOR_ALL_GROUP_PRIMITIVES( m_pgdp, fieldgrp , prim )
            {
                if( prim->getTypeId() == GA_PRIMVOLUME || prim->getTypeId() == GA_PRIMVDB ) 
                {
                    if( prim->getTypeId( ) == GA_PRIMVDB && ((GEO_PrimVDB*)prim)->getTupleSize() > 1 )
                        continue;
                    if( !fieldgrp )
                    {
                        // If no group set, then use predefined names
                        UT_String vol_name(name.get(prim->getMapOffset()));
                        if (vol_name.isstring())
                        {
                            if( vol_name == "density" )
                                return prim;
                        }
                    }
                    return prim;
                }
            }
        }
        else
        {
            // Return first suitable prim
            GA_FOR_ALL_GROUP_PRIMITIVES( m_pgdp, fieldgrp , prim )
            {
                if( prim->getTypeId() == GA_PRIMVOLUME || prim->getTypeId() == GA_PRIMVDB ) 
                {
                    if( prim->getTypeId( ) == GA_PRIMVDB && ((GEO_PrimVDB*)prim)->getTupleSize() > 1 )
                        continue;

                    return prim;
                }
            }

        }
    }

    else
        return 0;

    return 0;
}

bool
Field::getVelocityVolumePrimitive( const GEO_Primitive *prims[], bool get_first_if_no_name)
{
    if( !isValid( ) )
        return false;
    // TODO: Remove this condition for other fields
    if( m_type != Type::COLLISION )
        return false;

    prims[0] = prims[1] = prims[2] = 0;
    m_mean_vector_vol_is_vdb = false;
    if( m_geo_type == GeoType::SDF ||  m_geo_type == GeoType::FOG )
    {
        GOP_Manager manager;
        const GA_PrimitiveGroup *fieldvelgrp = 0;

        if( m_fieldvelgrp.isstring() )
            fieldvelgrp = manager.parsePrimitiveGroups( m_fieldvelgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);

        GA_ROHandleS name(m_pgdp->findPrimitiveAttribute("name"));
        if(name.isValid())
        {
            GEO_Primitive *prim;
            int i = 0;
            GA_FOR_ALL_GROUP_PRIMITIVES( m_pgdp, fieldvelgrp, prim )
            {
                if( prim->getTypeId() == GA_PRIMVOLUME || prim->getTypeId() == GA_PRIMVDB ) 
                {
                    //if( prim->getTypeId( ) == GA_PRIMVDB && ((GEO_PrimVDB*)prim)->getTupleSize() > 1 )
                        //return 0;
                    if( !fieldvelgrp )
                    {
                        // If no group set, then use predefined names
                        UT_String vol_name(name.get(prim->getMapOffset()));
                        if (vol_name.isstring())
                        {
                            if( vol_name == "vel.x" || vol_name == "v.x" || vol_name == "collisionvel.x" )
                            {
                                if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                    prims[0] = prim;
                                else if( prim->getTypeId() == GA_PRIMVDB  && ((GEO_PrimVDB*)prim)->getTupleSize() == 1)
                                {
                                    m_mean_vector_vol_is_vdb = true;
                                    prims[0] = prim;
                                }
                                else
                                    return false;
                            }
                            else if( vol_name == "vel.y" || vol_name == "v.y" || vol_name == "collisionvel.y" )
                            {
                                if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                    prims[1] = prim;
                                else if( prim->getTypeId() == GA_PRIMVDB  && ((GEO_PrimVDB*)prim)->getTupleSize() == 1)
                                    prims[1] = prim;
                                else
                                    return false;
                            }
                            else if( vol_name == "vel.z" || vol_name == "v.z" || vol_name == "collisionvel.z" )
                            {
                                if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                    prims[2] = prim;
                                else if( prim->getTypeId() == GA_PRIMVDB  && ((GEO_PrimVDB*)prim)->getTupleSize() == 1)
                                    prims[2] = prim;
                                else
                                    return false;
                            }
                            else if( vol_name == "vel" || vol_name == "v" || vol_name == "collisionvel" )
                            {
                                if( prim->getTypeId( ) == GA_PRIMVDB && ((GEO_PrimVDB*)prim)->getTupleSize() == 3 )
                                {
                                    prims[0] = prim; prims[1] = prim; prims[2] = prim;
                                    m_mean_vector_vol_is_vdb = true;
                                    return true;
                                }
                            }
                        }
                    }
                    else
                    {
                        // If group set, pick first three prims, or first vector
                        // VDB
                        switch( i )
                        {
                            case 0:
                                {
                                    // Prim 0
                                    if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                        prims[0] = prim;
                                    else if( prim->getTypeId() == GA_PRIMVDB )
                                    {
                                        if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                                            prims[0] = prim;
                                        else if( ((GEO_PrimVDB*)prim)->getTupleSize() == 3 )
                                        {
                                            prims[0] = prim; prims[1] = prim; prims[2] = prim;
                                            return true;
                                        }
                                        else
                                            return false;
                                    }
                                    else
                                        return false;
                                    break;
                                }
                            case 1:
                                {
                                    // Prim 1
                                    if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                        prims[1] = prim;
                                    else if( prim->getTypeId() == GA_PRIMVDB )
                                    {
                                        if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                                            prims[1] = prim;
                                        else
                                            return false;
                                    }
                                    else
                                        return false;
                                    break;
                                }
                            case 2:
                                {
                                    // Prim 2
                                    if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                        prims[2] = prim;
                                    else if( prim->getTypeId() == GA_PRIMVDB )
                                    {
                                        if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                                            prims[2] = prim;
                                        else
                                            return false;
                                    }
                                    else
                                        return false;
                                    break;
                                }
                        }
                    }
                }
                i++; // prim in group counter
            }

            // Check that everything has been ok and exit
            if( prims[0] != 0 && prims[1] != 0 && prims[2] != 0 )
                return true;
            else
                return false;
        }
        if( get_first_if_no_name && m_pgdp->getNumPrimitives() >= 3 )
        {
            const GEO_Primitive *prim;
            // Prim 0
            prim = m_pgdp->getGEOPrimitive(m_pgdp->primitiveOffset(0));
            if( prim->getTypeId() == GA_PRIMVOLUME ) 
                prims[0] = prim;
            else if( prim->getTypeId() == GA_PRIMVDB )
            {
                if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                    prims[0] = prim;
                else if( ((GEO_PrimVDB*)prim)->getTupleSize() == 3 )
                {
                    prims[0] = prim; prims[1] = prim; prims[2] = prim;
                    return true;
                }
                else
                    return false;
            }
            else
                return false;

            // Prim 1
            prim = m_pgdp->getGEOPrimitive(m_pgdp->primitiveOffset(1));
            if( prim->getTypeId() == GA_PRIMVOLUME ) 
                prims[1] = prim;
            else if( prim->getTypeId() == GA_PRIMVDB )
            {
                if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                    prims[1] = prim;
                else
                    return false;
            }
            else
                return false;

            // Prim 2
            prim = m_pgdp->getGEOPrimitive(m_pgdp->primitiveOffset(2));
            if( prim->getTypeId() == GA_PRIMVOLUME ) 
                prims[2] = prim;
            else if( prim->getTypeId() == GA_PRIMVDB )
            {
                if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                    prims[2] = prim;
                else
                    return false;
            }
            else
                return false;

            return true;
        }
        else
            return false;
    }
    else
        return false;

    return false;

    return false;
}

bool
Field::getForceVolumePrimitive( const GEO_Primitive *prims[], bool get_first_if_no_name)
{
    if( !isValid( ) )
        return false;

    prims[0] = prims[1] = prims[2] = 0;
    m_mean_vector_vol_is_vdb = false;
    if( m_geo_type == GeoType::SDF ||  m_geo_type == GeoType::FOG )
    {
        GOP_Manager manager;
        const GA_PrimitiveGroup *fieldvelgrp = 0;

        if( m_fieldvelgrp.isstring() )
            fieldvelgrp = manager.parsePrimitiveGroups( m_fieldvelgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);

        GA_ROHandleS name(m_pgdp->findPrimitiveAttribute("name"));
        if(name.isValid())
        {
            GEO_Primitive *prim;
            int i = 0;
            GA_FOR_ALL_GROUP_PRIMITIVES( m_pgdp, fieldvelgrp, prim )
            {
                if( prim->getTypeId() == GA_PRIMVOLUME || prim->getTypeId() == GA_PRIMVDB ) 
                {
                    if( !fieldvelgrp )
                    {
                        // If no group set, then use predefined names
                        UT_String vol_name(name.get(prim->getMapOffset()));
                        if (vol_name.isstring())
                        {
                            if( vol_name == "force.x" )
                            {
                                if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                    prims[0] = prim;
                                else if( prim->getTypeId() == GA_PRIMVDB  && ((GEO_PrimVDB*)prim)->getTupleSize() == 1)
                                {
                                    m_mean_vector_vol_is_vdb = true;
                                    prims[0] = prim;
                                }
                                else
                                    return false;
                            }
                            else if( vol_name == "force.y" )
                            {
                                if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                    prims[1] = prim;
                                else if( prim->getTypeId() == GA_PRIMVDB  && ((GEO_PrimVDB*)prim)->getTupleSize() == 1)
                                    prims[1] = prim;
                                else
                                    return false;
                            }
                            else if( vol_name == "force.z" )
                            {
                                if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                    prims[2] = prim;
                                else if( prim->getTypeId() == GA_PRIMVDB  && ((GEO_PrimVDB*)prim)->getTupleSize() == 1)
                                    prims[2] = prim;
                                else
                                    return false;
                            }
                            else if( vol_name == "force" )
                            {
                                if( prim->getTypeId( ) == GA_PRIMVDB && ((GEO_PrimVDB*)prim)->getTupleSize() == 3 )
                                {
                                    prims[0] = prim; prims[1] = prim; prims[2] = prim;
                                    m_mean_vector_vol_is_vdb = true;
                                    return true;
                                }
                            }
                        }
                    }
                    else
                    {
                        // If group set, pick first three prims, or first vector
                        // VDB
                        switch( i )
                        {
                            case 0:
                                {
                                    // Prim 0
                                    if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                        prims[0] = prim;
                                    else if( prim->getTypeId() == GA_PRIMVDB )
                                    {
                                        if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                                            prims[0] = prim;
                                        else if( ((GEO_PrimVDB*)prim)->getTupleSize() == 3 )
                                        {
                                            prims[0] = prim; prims[1] = prim; prims[2] = prim;
                                            return true;
                                        }
                                        else
                                            return false;
                                    }
                                    else
                                        return false;
                                    break;
                                }
                            case 1:
                                {
                                    // Prim 1
                                    if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                        prims[1] = prim;
                                    else if( prim->getTypeId() == GA_PRIMVDB )
                                    {
                                        if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                                            prims[1] = prim;
                                        else
                                            return false;
                                    }
                                    else
                                        return false;
                                    break;
                                }
                            case 2:
                                {
                                    // Prim 2
                                    if( prim->getTypeId() == GA_PRIMVOLUME ) 
                                        prims[2] = prim;
                                    else if( prim->getTypeId() == GA_PRIMVDB )
                                    {
                                        if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                                            prims[2] = prim;
                                        else
                                            return false;
                                    }
                                    else
                                        return false;
                                    break;
                                }
                        }
                    }
                }
                i++; // prim in group counter
            }

            // Check that everything has been ok and exit
            if( prims[0] != 0 && prims[1] != 0 && prims[2] != 0 )
                return true;
            else
                return false;
        }
        if( get_first_if_no_name && m_pgdp->getNumPrimitives() >= 3 )
        {
            const GEO_Primitive *prim;
            // Prim 0
            prim = m_pgdp->getGEOPrimitive(m_pgdp->primitiveOffset(0));
            if( prim->getTypeId() == GA_PRIMVOLUME ) 
                prims[0] = prim;
            else if( prim->getTypeId() == GA_PRIMVDB )
            {
                if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                    prims[0] = prim;
                else if( ((GEO_PrimVDB*)prim)->getTupleSize() == 3 )
                {
                    prims[0] = prim; prims[1] = prim; prims[2] = prim;
                    return true;
                }
                else
                    return false;
            }
            else
                return false;

            // Prim 1
            prim = m_pgdp->getGEOPrimitive(m_pgdp->primitiveOffset(1));
            if( prim->getTypeId() == GA_PRIMVOLUME ) 
                prims[1] = prim;
            else if( prim->getTypeId() == GA_PRIMVDB )
            {
                if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                    prims[1] = prim;
                else
                    return false;
            }
            else
                return false;

            // Prim 2
            prim = m_pgdp->getGEOPrimitive(m_pgdp->primitiveOffset(2));
            if( prim->getTypeId() == GA_PRIMVOLUME ) 
                prims[2] = prim;
            else if( prim->getTypeId() == GA_PRIMVDB )
            {
                if( ((GEO_PrimVDB*)prim)->getTupleSize() == 1 )
                    prims[2] = prim;
                else
                    return false;
            }
            else
                return false;

            return true;
        }
        else
            return false;
    }
    else
        return false;

    return false;

    return false;
}

bool 
Field::getFieldData(  )
{
    std::cout << "Update Field data!!!!!!!!!!!!!!!!" << std::endl;
    // reset mean prims
    m_mean_vol_prim = 0;
    m_mean_vector_vol_prims[0] = m_mean_vector_vol_prims[1] = m_mean_vector_vol_prims[2] = 0;
    m_hasvel_vols = false;

    // Number of threads used by the particle system:
    //UT_ThreadFarm pool;
    //m_nthreads = pool.getEntries();
    //cout << "Number of threads: " << m_nthreads << endl;

    //cout << "Geo type: " << int(m_geo_type) << endl;
    switch( m_type )
    {
        case Type::COLLISION :
            {
                switch( m_geo_type )
                {
                    case GeoType::SDF :
                        {
                            // SDF Collision
                            m_mean_vol_prim = getCollisionVolumePrimitive(  );
                            if( !m_mean_vol_prim )
                                return false;
                            if( m_mean_vol_prim->getTypeId() == GA_PRIMVOLUME )
                            {
                                m_mean_vol_is_vdb = false;
                            }
                            else if( m_mean_vol_prim->getTypeId() == GA_PRIMVDB )
                            {
                                m_mean_vol_is_vdb = true;
                            }
                            if( getVelocityVolumePrimitive( m_mean_vector_vol_prims ) )
                                m_hasvel_vols = true;
                            break;
                        }
                    case GeoType::FOG :
                        {
                            // FOG density volume collision
                            m_mean_vol_prim = getDensityVolumePrimitive(  );
                            if( !m_mean_vol_prim )
                                return false;
                            if( m_mean_vol_prim->getTypeId() == GA_PRIMVOLUME )
                            {
                                m_mean_vol_is_vdb = false;
                            }
                            else if( m_mean_vol_prim->getTypeId() == GA_PRIMVDB )
                            {
                                m_mean_vol_is_vdb = true;
                            }
                            if( getVelocityVolumePrimitive( m_mean_vector_vol_prims ) )
                                m_hasvel_vols = true;
                            break;
                        }
                    case GeoType::META :
                        {
                            // Metaballs collisions
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);
                            m_mballs_expr = m_mballs.preCompute( const_cast<GU_Detail*>( m_pgdp ), 
                                    const_cast<GA_PrimitiveGroup*>(fieldgrp) );
                            if( !m_mballs_expr )
                                return false;
                            m_v_ref = m_pgdp->findPointAttribute( "v" );
                            if( m_v_ref.isValid( ) )
                            {
                                m_has_v = true;
                                m_v_hnd.bind( m_v_ref.getAttribute( ) );
                            }
                            else
                                m_has_v = false;
                            break;
                        }
                    case GeoType::POLY :
                        {
                            // Polygons collisions
                            // Create intersect cache
                            if( !m_intersect )
                                m_intersect = new GU_RayIntersect();
                            if( !m_intersect2 )
                                m_intersect2 = new GU_RayIntersect();
                            if( !m_intersect3 )
                                m_intersect3 = new GU_RayIntersect();
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;
                            const GA_PrimitiveGroup *fieldgrp2 = 0;
                            const GA_PrimitiveGroup *fieldgrp3 = 0;

                            if( m_fieldgrp.isstring() )
                            {
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);
                                if( m_pgdp_aux1 )
                                    fieldgrp2 = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp_aux1 ), 1, 0, false, 0, true);
                                if( m_pgdp_aux2 )
                                    fieldgrp3 = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp_aux2 ), 1, 0, false, 0, true);
                            }
                            m_intersect->init( m_pgdp, fieldgrp );
                            if( m_pgdp_aux1 )
                                m_intersect2->init( m_pgdp_aux1, fieldgrp2 );
                            if( m_pgdp_aux2 )
                            {
                                m_intersect3->init( m_pgdp_aux2, fieldgrp3 );
                            }

                            // Check useful attributes
                            m_v_ref = m_pgdp->findPointAttribute( "v" );
                            if( m_v_ref.isValid( ) )
                            {
                                m_has_v = true;
                                m_v_hnd.bind( m_v_ref.getAttribute( ) );
                                //cout << "Vel at point 0 " << m_v_hnd.get( m_pgdp->pointOffset(0) ) << endl;
                            }
                            else
                                m_has_v = false;
                            m_N_ref = m_pgdp->findPointAttribute( "N" );
                            if( m_N_ref.isValid( ) )
                            {
                                m_has_N = true;
                                m_N_hnd.bind( m_N_ref.getAttribute( ) );
                            }
                            else
                                m_has_N = false;

                            if( m_pgdp_aux1 )
                            {
                                if( m_has_v )
                                {
                                    m_v2_ref = m_pgdp_aux1->findPointAttribute( "v" );
                                    if( m_v2_ref.isValid( ) )
                                    {
                                        m_v2_hnd.bind( m_v2_ref.getAttribute( ) );
                                    }
                                    else
                                        return false;

                                }
                                if( m_has_N )
                                {
                                    m_N2_ref = m_pgdp_aux1->findPointAttribute( "N" );
                                    if( m_N2_ref.isValid( ) )
                                    {
                                        m_N2_hnd.bind( m_N2_ref.getAttribute( ) );
                                    }
                                    else
                                        return false;
                                }
                            }
                            // TODO: scan height of both geos
                            //cout << "End geo first point" << m_pgdp->getPos3(m_pgdp->pointOffset(0)) << endl;
                            //if( m_pgdp_next )
                            //{
                                //cout << "Start geo first point" << m_pgdp_next->getPos3(m_pgdp2->pointOffset(0)) << endl;
                            //}
                            break;
                        }
                    default:
                        {
                            return false;
                        }

                        break;
                }

                break;
            }

        case Type::FORCE :
            {
                std::cout << "Try to get field data for a force field" << std::endl;
                switch( m_geo_type )
                {
                    case GeoType::SDF :
                        {
                            // SDF Force not supported
                            return false;
                        }
                    case GeoType::FOG :
                        {
                            // FOG force field
                            if( !getForceVolumePrimitive( m_mean_vector_vol_prims ) )
                                return false;
                            m_hasvel_vols = true;
                            m_mean_vol_prim = m_mean_vector_vol_prims[0] ;
                            if( !m_mean_vol_prim )
                                return false;
                            if( m_mean_vol_prim->getTypeId() == GA_PRIMVOLUME )
                            {
                                m_mean_vol_is_vdb = false;
                            }
                            else if( m_mean_vol_prim->getTypeId() == GA_PRIMVDB )
                            {
                                m_mean_vol_is_vdb = true;
                            }
                            break;
                        }
                    case GeoType::META :
                        {
                            // Metaballs collisions
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);
                            m_mballs_expr = m_mballs.preCompute( const_cast<GU_Detail*>( m_pgdp ), 
                                    const_cast<GA_PrimitiveGroup*>(fieldgrp) );
                            if( !m_mballs_expr )
                                return false;
                            m_force_ref = m_pgdp->findPointAttribute( "force" );
                            if( m_force_ref.isValid( ) )
                            {
                                m_force_hnd.bind( m_force_ref.getAttribute( ) );
                            }
                            else
                                return false;
                            break;
                        }
                    case GeoType::POLY :
                        {
                            // Polygons force field
                            // Create intersect cache
                            if( !m_intersect )
                                m_intersect = new GU_RayIntersect();
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                            {
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);
                            }
                            m_intersect->init( m_pgdp, fieldgrp );

                            // TODO: Force attr is optional for poly field.
                            // Should appear in outliner if detected
                            // Check useful attributes
                            m_force_ref = m_pgdp->findPointAttribute( "force" );
                            if( m_force_ref.isValid( ) )
                            {
                                m_force_hnd.bind( m_force_ref.getAttribute( ) );
                            }
                            else
                                return false;
                            break;
                        }
                    case GeoType::PTC :
                        {
                            // Point cloud force field

                            // Check needed attributes
                            m_force_ref = m_pgdp->findPointAttribute( "force" );
                            if( m_force_ref.isValid( ) )
                            {
                                m_force_hnd.bind( m_force_ref.getAttribute( ) );
                            }
                            else
                                return false;
                            break;
                        }
                    default:
                        {
                            return false;
                        }

                        break;
                }

                break;
            }
            // TODO: add velocity/advect field
            // TODO: add drag field
            // TODO: add kill field
            // TODO: add target field
            // TODO: add density field

        default :
            return false;
    }


    return true;
}

UT_String 
Field::fieldTypeName ( )
{
    UT_String buf;

    switch( m_type )
    {
        case Type::FIELD_NOT_SUPPORTED  :
            buf = "NotSupported";
            break;
        case Type::DENSITY  :
            buf = "Density";
            break;
        case Type::COLLISION :
            buf = "Collision";
            break;
        case Type::FORCE  :
            buf = "Force";
            break;
        case Type::ADVECT  :
            buf = "Advect";
            break;
        case Type::KILL  :
            buf = "Kill";
            break;
        case Type::DRAG  :
            buf = "Drag";
            break;

        default:
            break;
    }

    buf.hardenIfNeeded();
    return buf;

}

UT_String 
Field::fieldOutliner ( int indent )
{
    UT_String buf;
    UT_String buf2, buf3;

    if( !m_pgdp )
        return buf;

    buf2.sprintf("%*c- Type: %s\n", indent, ' ', fieldTypeName().buffer());
    buf += buf2;
    UT_String path;
    m_sopnode->getFullPath(path);
    buf2.sprintf("%*c- Source geometry from %s\n", indent, ' ', path.buffer());
    buf += buf2;
    if( m_fieldgrp.isstring( ) )
    {
        buf2.sprintf( "%*cUsing primitives from group: %s\n", indent+2, ' ', m_fieldgrp.buffer() );
        buf += buf2;
        GOP_Manager manager;
        const GA_PrimitiveGroup *fieldgrp = 0;
        fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);
        if( !fieldgrp || !fieldgrp->entries() )
        {
            buf2.sprintf( "%*cWARNING: group %s is empty\n", indent+4, ' ', m_fieldgrp.buffer() );
            buf += buf2;
        }
    }

    if( !isValid() ) 
    {
        buf2.sprintf( "%*cERROR: Invalid field!\n", indent, ' ' );
        buf += buf2;
        buf2.sprintf( "%*cUsually this is related to unsupported geometry or not being recognised correctly.\n", indent+2, ' ' );
        buf += buf2;
        buf2.sprintf( "%*cIf you are using groups check that they are not empty.\n", indent+2, ' ' );
        buf += buf2;
        buf2.sprintf( "%*cIf you are not using them but have named volumes, check that names are actually supported for the field type. Check node help.\n", indent+2, ' ' );
        buf += buf2;
    }
    else
    {
        GA_ROHandleS name(m_pgdp->findPrimitiveAttribute("name"));
        switch ( m_geo_type )
        {
            case GeoType::SDF : case GeoType::FOG :
                {
                    // Volume field
                    buf2.sprintf( "%*c- Geometry type: Volumes\n", indent, ' ');
                    buf += buf2;
                    // Field with scalar field and possibly a velocity field
                    if( m_type == Type::DENSITY || m_type == Type::COLLISION )
                    {
                        if ( !m_mean_vol_prim )
                        {
                            buf2.sprintf( "%*c%*cError getting volumes from field\n", indent, ' ', 2, ' ' );
                            buf += buf2;
                            break;
                        }
                        if( name.isValid( ) )
                        {
                            buf2.sprintf( "%*c%*c- Volume primitive: %d ( %s )\n",
                                    indent, ' ', 2, ' ',
                                    (int)m_mean_vol_prim->getMapIndex(), 
                                    name.get(m_mean_vol_prim->getMapOffset())
                                    );
                            if( m_geo_type ==  GeoType::SDF && m_type == Type::COLLISION
                                    && !strcmp(name.get(m_mean_vol_prim->getMapOffset()), "collision" ) )
                            {
                                buf2.sprintf( "%*c%*c- Volume primitive: %d ( %s ). Collision volumes named collision are automatically inverted.\n",
                                        indent, ' ', 2, ' ',
                                        (int)m_mean_vol_prim->getMapIndex(), 
                                        name.get(m_mean_vol_prim->getMapOffset())
                                        );

                            }
                        }
                        else
                            buf2.sprintf( "%*c%*c- Volume primitive: %d\n",
                                    indent, ' ', 2, ' ',
                                    (int)m_mean_vol_prim->getMapIndex() 
                                    );
                        buf += buf2;
                        // Velocity volumes
                        if( m_fieldvelgrp.length( ) )
                        {
                            buf2.sprintf( "%*c- Using group %s for velocity volumes\n", 
                                    indent+2, ' ', m_fieldvelgrp.buffer() );
                            buf += buf2;
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldvelgrp = 0;
                            fieldvelgrp = manager.parsePrimitiveGroups( m_fieldvelgrp, const_cast<GU_Detail*>( m_pgdp ), 1, 0, false, 0, true);
                            if( !fieldvelgrp || !fieldvelgrp->entries() )
                            {
                                buf2.sprintf( "%*cWARNING: group %s is empty\n", indent+4, ' ', m_fieldgrp.buffer() );
                                buf += buf2;
                            }
                        }
                        if( m_hasvel_vols )
                        {
                            if( name.isValid( ) )
                                buf2.sprintf( "%*c%*c- Velocity volume primitives: %d %d %d ( %s, %s, %s )\n",
                                        indent, ' ', 2, ' ',
                                        (int)m_mean_vector_vol_prims[0]->getMapIndex(), 
                                        (int)m_mean_vector_vol_prims[1]->getMapIndex(),
                                        (int)m_mean_vector_vol_prims[2]->getMapIndex(),
                                        name.get(m_mean_vector_vol_prims[0]->getMapOffset()),
                                        name.get(m_mean_vector_vol_prims[1]->getMapOffset()),
                                        name.get(m_mean_vector_vol_prims[2]->getMapOffset())
                                        );
                            else
                                buf2.sprintf( "%*c%*c- Velocity volume primitives: %d %d %d\n ",
                                        indent, ' ', 2, ' ',
                                        (int)m_mean_vector_vol_prims[0]->getMapIndex(), 
                                        (int)m_mean_vector_vol_prims[1]->getMapIndex(),
                                        (int)m_mean_vector_vol_prims[2]->getMapIndex()
                                        );
                            buf += buf2;
                        }

                    }
                    // Field with just scalar field
                    else if( m_type == Type::KILL || m_type == Type::DRAG )
                    {
                        if ( !m_mean_vol_prim )
                        {
                            buf2.sprintf( "%*c%*cError getting volumes from field\n", indent, ' ', 2, ' ' );
                            buf += buf2;
                            break;
                        }
                        if( name.isValid( ) )
                            buf2.sprintf( "%*c%*c- Volume primitive: %d ( %s )\n",
                                    indent, ' ', 2, ' ',
                                    (int)m_mean_vol_prim->getMapIndex(), 
                                    name.get(m_mean_vol_prim->getMapOffset())
                                    );
                        else
                            buf2.sprintf( "%*c%*c- Volume primitive: %d\n",
                                    indent, ' ', 2, ' ',
                                    (int)m_mean_vol_prim->getMapIndex() 
                                    );
                        buf += buf2;

                    }
                    // Vector field
                    else if( m_type == Type::FORCE || m_type == Type::ADVECT )
                    {
                        if ( !m_mean_vector_vol_prims[0] )
                        {
                            buf2 += "\t- Error getting volumes from field\n";
                            buf += buf2;
                            break;
                        }
                        if( name.isValid( ) )
                            buf2.sprintf( "%*c%*c- Volume primitives: %d %d %d ( %s, %s, %s )\n",
                                    indent, ' ', 2, ' ',
                                    (int)m_mean_vector_vol_prims[0]->getMapIndex(), 
                                    (int)m_mean_vector_vol_prims[1]->getMapIndex(),
                                    (int)m_mean_vector_vol_prims[2]->getMapIndex(),
                                    name.get(m_mean_vector_vol_prims[0]->getMapOffset()),
                                    name.get(m_mean_vector_vol_prims[1]->getMapOffset()),
                                    name.get(m_mean_vector_vol_prims[2]->getMapOffset())
                                    );
                        else
                            buf2.sprintf( "%*c%*c- Volume primitives: %d %d %d\n ",
                                    indent, ' ', 2, ' ',
                                    (int)m_mean_vector_vol_prims[0]->getMapIndex(), 
                                    (int)m_mean_vector_vol_prims[1]->getMapIndex(),
                                    (int)m_mean_vector_vol_prims[2]->getMapIndex()
                                    );
                        buf += buf2;
                    }
                    else
                    {
                        return buf;
                    }

                    break;
                }
            case GeoType::META :
                {
                    // Metaball field
                    buf2.sprintf( "%*c- Geometry type: Metaballs\n", indent, ' ');
                    buf += buf2;

                    break;
                }
            case GeoType::POLY :
                {
                    // Polygons field
                    buf2.sprintf( "%*c- Geometry type: Surface (polygons, polysoups, NURBS or primitives)\n", indent, ' ');
                    buf += buf2;
                    if( m_has_N )
                        buf2.sprintf( "%*c- Using Normal attribute\n", indent, ' ');
                    else
                    {
                        buf2.sprintf( "%*c- Normal attribute not detected. Normal will be calculated from the geometry, this doesn't works with Polysoups\n", indent, ' ');

                    }
                    buf += buf2;

                    break;
                }
            case GeoType::PTC :
                {
                    // Point cloud field
                    buf2.sprintf( "%*c- Geometry type: Point cloud\n", indent, ' ');
                    buf += buf2;

                    break;
                }

            default:
                break;

        }
    }
    if( m_has_v )
    {
        buf2.sprintf( "%*c- Using collider velocity attribute\n", indent, ' ');
        buf += buf2;
    }


    buf.hardenIfNeeded();
    return buf;
}

void 
Field::calculateBBox (  )
{
    switch( m_geo_type )
    {
        case GeoType::SDF: case GeoType::FOG:
            {
                if( !m_mean_vol_prim )
                {
                    m_bbox.makeInvalid();
                }
                if( !m_mean_vol_prim->getBBox( &m_bbox ) )
                    m_bbox.makeInvalid();
                break;
            }
        case GeoType::META: case GeoType::POLY:
            {
                if( !m_pgdp->getBBox( &m_bbox ) )
                    m_bbox.makeInvalid();
                break;
            }
        default:
            m_bbox.makeInvalid();
            break;
    }
    if( m_bbox.xsize( ) < tol || m_bbox.ysize() < tol || m_bbox.zsize() < tol )
        m_bbox.makeInvalid();
    else
    {
        // Enlarge bounds by 10%
        m_bbox.expandBounds( 0.1, 0.0 );
    }
    //cout << "Is Col bbox valid?: " << m_bbox.isValid() << endl;
    //cout << "BBox: " << m_bbox << endl;
}

void 
Field::calculateBBox2 (  )
{
    if( !m_pgdp->getBBox( &m_bbox2 ) )
        m_bbox2.makeInvalid();

    if( m_bbox2.xsize( ) < tol || m_bbox2.ysize() < tol || m_bbox2.zsize() < tol )
        m_bbox2.makeInvalid();
    else
    {
        // Enlarge bounds by 10%
        m_bbox2.expandBounds( 0.1, 0.0 );
    }
}

const UT_BoundingBox& 
Field::getBBox (  ) const
{
    return m_bbox;
}

const UT_BoundingBox& 
Field::getBBox2 (  ) const
{
    return m_bbox2;
}

// XXX: DEPRECATED
void 
Field::solveCollisionPos ( UT_Vector3 &pos, const UT_Vector3 volgrad, float volsample )
{
    // Change position based on collision field geo type
    // Assume collision has happened and move point to surface
    switch( m_geo_type )
    {
        case GeoType::SDF:
            if( volsample < 0 )
                pos += -volsample * volgrad;
            break;
        case GeoType::FOG:
            // Do nothing for fog
            break;
        case GeoType::META:
            // Do nothing for metaballs
            break;
        case GeoType::POLY:
            break;
        default:
            break;
    }
}

bool 
Field::solveFieldCollision ( ParticleProperties &properties )
{
    if( !isValid( ) )
        return false;
    if( m_type != Type::COLLISION )
        return false;
    UT_Vector3 colP(0.0, 0.0, 0.0);
    UT_Vector3 colN(0.0, 0.0, 0.0);
    UT_Vector3 colV(0.0, 0.0, 0.0);
    float vol_val;
    bool hasCollided = false; // has collision being detected?
    bool fixP = false; // needs collision solver fix current point position?
    //bool hasOriginalPosCollided = false;
    short inv = ( ( m_invert ) ? -1 : 1 ) * ( ( m_force_field_invert ) ? -1 : 1 );
    UT_Vector3 sample_pos( properties.pos );

    if(getBehaviour() == NOCOLLISION || getBehaviour() == SPLIT)
        return false;

    // Collision detection
    switch( m_geo_type )
    {
        case GeoType::SDF :
            {
                // SDF Collision
                // Quick before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    break;

                if( !m_mean_vol_prim )
                    return false;
                if( !m_mean_vol_is_vdb )
                {
                    // Houdini Volume
                    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                    if( m_col_offset )
                    {
                        // apply offset
                        //hasOriginalPosCollided = ( vol->getValue( sample_pos ) * inv ) < 0;
                        colN = vol->getGradient( sample_pos ) * inv ;
                        colN.normalize();
                        sample_pos += colN * -m_col_offset;
                    }
                    vol_val = vol->getValue( sample_pos ) * inv ;
                    if( vol_val < 0 )
                    {
                        hasCollided = true;
                        if( !m_col_offset )
                        {
                            colN = vol->getGradient( sample_pos ) * inv ;
                            colN.normalize();
                        }
                    }
                    else if( m_col_threshold )
                    {
                        // Do collision threshold
                        if( vol_val <= m_col_threshold )
                        {
                            // Simulate random collision inside the threshold
                            if( SYSfastRandom( m_seed ) < m_threshold_prob )
                            {
                                hasCollided = true;
                                if( !m_col_offset )
                                {
                                    colN = vol->getGradient( sample_pos ) * inv ;
                                    colN.normalize();
                                }

                            }

                        }

                    }
                }
                else
                {
                    // VDB volume
                    GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                    if( m_col_offset )
                    {
                        // apply offset
                        //hasOriginalPosCollided = ( vdb->getValueF( sample_pos ) * inv ) < 0;
                        colN = vdb->getGradient( sample_pos ) * inv ;
                        colN.normalize();
                        sample_pos += colN * m_col_offset;
                    }
                    vol_val = vdb->getValueF( sample_pos ) * inv ;
                    if( vol_val < 0 )
                    {
                        hasCollided = true;
                        if( !m_col_offset )
                        {
                            colN = vdb->getGradient( sample_pos ) * inv ;
                            colN.normalize();
                        }
                    }
                    else if( m_col_threshold )
                    {
                        // Do collision threshold
                        if( vol_val <= m_col_threshold )
                        {
                            // Simulate random collision inside the threshold
                            if( SYSfastRandom( m_seed ) < m_threshold_prob )
                            {
                                hasCollided = true;
                                if( !m_col_offset )
                                {
                                    colN = vdb->getGradient( sample_pos ) * inv ;
                                    colN.normalize();
                                }

                            }

                        }

                    }
                }

                // Get velocity volumes
                if( hasCollided && m_hasvel_vols )
                {
                    if( !m_mean_vector_vol_is_vdb )
                    {
                        GEO_PrimVolume *vol0 = (GEO_PrimVolume *)m_mean_vector_vol_prims[0];
                        GEO_PrimVolume *vol1 = (GEO_PrimVolume *)m_mean_vector_vol_prims[1];
                        GEO_PrimVolume *vol2 = (GEO_PrimVolume *)m_mean_vector_vol_prims[2];
                        colV.assign(vol0->getValue( sample_pos ),
                                vol1->getValue( sample_pos ),
                                vol2->getValue( sample_pos ));

                    }
                    else
                    {
                        GEO_PrimVDB *vdb0 = (GEO_PrimVDB *)m_mean_vector_vol_prims[0];
                        GEO_PrimVDB *vdb1 = (GEO_PrimVDB *)m_mean_vector_vol_prims[1];
                        GEO_PrimVDB *vdb2 = (GEO_PrimVDB *)m_mean_vector_vol_prims[2];
                        if( vdb0->getTupleSize( ) == 3 )
                        {
                            //colV.assign( vdb0->getValueV3( properties.pos ) );
                            colV = vdb0->getValueV3( sample_pos );
                        }
                        else
                        {
                            colV.assign(vdb0->getValueF( sample_pos ),
                                    vdb1->getValueF( sample_pos ),
                                    vdb2->getValueF(sample_pos ));
                        }
                    }
                }

                // Get collision position
                if( hasCollided &&  vol_val < 0  )
                {
                    colP = properties.pos + ( colN * ( -vol_val + m_col_offset ) );
                    fixP = true;
                }

                break;
            }
        case GeoType::FOG :
            {
                // FOG density volume collision
                // Quick before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    break;

                if( !m_mean_vol_prim )
                    return false;
                if( !m_mean_vol_is_vdb )
                {
                    // Houdini Volume
                    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                    if( m_col_offset )
                    {
                        // apply offset
                        //hasOriginalPosCollided = 
                        //( m_invert ? 1 - vol->getValue( sample_pos ) : vol->getValue( sample_pos ) ) < 0;
                        colN = vol->getGradient( sample_pos ) ;
                        colN.normalize();
                        sample_pos += colN * -m_col_offset;
                    }
                    vol_val = SYSclamp( m_invert ? 1 - vol->getValue( sample_pos ) : 
                            vol->getValue( sample_pos ),
                            0.0, 1.0 ) ;
                    float col_prob = SYSfastRandom( m_seed );
                    if( vol_val >= col_prob )
                    {
                        hasCollided = true;
                        if( !m_col_offset )
                        {
                            colN = vol->getGradient( sample_pos ) ;
                            colN.normalize();
                        }
                    }
                    else if( m_col_threshold )
                    {
                        // Do collision threshold
                        if( vol_val <= m_col_threshold )
                        {
                            // Simulate random collision inside the threshold
                            if( SYSfastRandom( m_seed ) < m_threshold_prob )
                            {
                                hasCollided = true;
                                if( !m_col_offset )
                                {
                                    colN = vol->getGradient( sample_pos ) ;
                                    colN.normalize();
                                }

                            }

                        }

                    }
                }
                else
                {
                    // VDB volume
                    GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                    if( m_col_offset )
                    {
                        // apply offset
                        //hasOriginalPosCollided = 
                        //( m_invert ? 1 - vdb->getValueF( sample_pos ) : vdb->getValueF( sample_pos ) ) < 0;
                        colN = vdb->getGradient( sample_pos ) ;
                        colN.normalize();
                        sample_pos += colN * m_col_offset;
                    }
                    vol_val = SYSclamp( m_invert ? 1 - vdb->getValueF( sample_pos ) : 
                            vdb->getValueF( sample_pos ),
                            0.0, 1.0 ) ;
                    float col_prob = SYSfastRandom( m_seed );
                    if( vol_val >= col_prob )
                    {
                        hasCollided = true;
                        if( !m_col_offset )
                        {
                            colN = vdb->getGradient( sample_pos ) ;
                            colN.normalize();
                        }
                    }
                    else if( m_col_threshold )
                    {
                        // Do collision threshold
                        if( vol_val <= m_col_threshold )
                        {
                            // Simulate random collision inside the threshold
                            if( SYSfastRandom( m_seed ) < m_threshold_prob )
                            {
                                hasCollided = true;
                                if( !m_col_offset )
                                {
                                    colN = vdb->getGradient( sample_pos ) ;
                                    colN.normalize();
                                }

                            }

                        }

                    }
                }
                if( hasCollided && m_hasvel_vols )
                {
                    if( !m_mean_vector_vol_is_vdb )
                    {
                        GEO_PrimVolume *vol0 = (GEO_PrimVolume *)m_mean_vector_vol_prims[0];
                        GEO_PrimVolume *vol1 = (GEO_PrimVolume *)m_mean_vector_vol_prims[1];
                        GEO_PrimVolume *vol2 = (GEO_PrimVolume *)m_mean_vector_vol_prims[2];
                        colV.assign(vol0->getValue( sample_pos ),
                                vol1->getValue( sample_pos ),
                                vol2->getValue( sample_pos ));

                    }
                    else
                    {
                        GEO_PrimVDB *vdb0 = (GEO_PrimVDB *)m_mean_vector_vol_prims[0];
                        GEO_PrimVDB *vdb1 = (GEO_PrimVDB *)m_mean_vector_vol_prims[1];
                        GEO_PrimVDB *vdb2 = (GEO_PrimVDB *)m_mean_vector_vol_prims[2];
                        if( vdb0->getTupleSize( ) == 3 )
                        {
                            //colV.assign( vdb0->getValueV3( properties.pos ) );
                            colV = vdb0->getValueV3( sample_pos );
                        }
                        else
                        {
                            colV.assign(vdb0->getValueF( sample_pos ),
                                    vdb1->getValueF( sample_pos ),
                                    vdb2->getValueF(sample_pos ));
                        }
                    }
                }
                break;
            }
        case GeoType::META :
            {
                // Quick before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    break;

                if( m_col_offset )
                {
                    // apply offset
                    //hasOriginalPosCollided = 
                    //( m_invert ? 1 - vdb->getValueF( sample_pos ) : vdb->getValueF( sample_pos ) ) < 0;
                    m_mballs_expr->grad( sample_pos, colN );
                    colN.normalize();
                    sample_pos += colN * m_col_offset;
                }
                // Metaballs collisions
                float den = SYSclamp( m_mballs_expr->density( sample_pos ), 0.0, 1.0 );
                if ( !den )
                    return false;
                if( m_invert)
                    den = 1 - den;
                // Random hit based on density
                if( den >= SYSfastRandom( m_seed ) )
                {
                    hasCollided = true;
                    if( !m_col_offset )
                    {
                        m_mballs_expr->grad( sample_pos, colN );
                        colN.normalize();
                    }
                }
                else if( m_col_threshold )
                {
                    // Do collision threshold
                    if( den <= m_col_threshold )
                    {
                        // Simulate random collision inside the threshold
                        if( SYSfastRandom( m_seed ) < m_threshold_prob )
                        {
                            hasCollided = true;
                            if( !m_col_offset )
                            {
                                m_mballs_expr->grad( sample_pos, colN );
                                colN.normalize();
                            }

                        }

                    }

                }
                if( m_has_v )
                {
                    float mballs_v[3] = {0, 0, 0};
                    m_mballs.computeAttribute( sample_pos, mballs_v, m_v_ref, 3 );
                    colV.assign( mballs_v[0], mballs_v[1], mballs_v[2] );
                }

                break;
            }
        case GeoType::POLY :
            {
                // Polygons collisions
                UT_Vector3 colUVW( 0, 0, 0 );
                const GEO_Primitive *colPrim = 0;
                float colLift = 0;
                UT_Vector3 dir( sample_pos - properties.initpos );
                if( m_col_offset )
                {
                    dir.normalize();
                    sample_pos += dir * m_col_offset;
                    dir =  sample_pos - properties.initpos;
                }
                // If final position is inside final sample geo we need to
                // perform collision detection
                if( m_bbox.isValid() && m_bbox.isInside( properties.pos ) )
                {
                    if( solveRayCollision( properties.initpos, dir, m_intersect, colUVW, &colPrim ) )
                    {
                        //std::cout << "Collision detected!" << std::endl;
                        hasCollided = true;
                        colLift = 1e-1F;
                    }
                    else if( solveRayIsInside( sample_pos, m_intersect ) )
                    {
                        // Particle is inside so we have a miss collision
                        // check
                        // Check collision with initial shape if topologies
                        // are the "same"
                        dir =  sample_pos - properties.initpos;
                        float dist = 0;
                        if( m_is_aux_same_topo && m_intersect2 &&
                                solveRayCollision( properties.initpos, dir, m_intersect2, colUVW, &colPrim ) )
                        {
                            //cout << "\tCollision with start geo detected!!" << endl;
                            hasCollided = true;
                            // Get prim with same index but from final geo
                            colPrim = m_pgdp->getGEOPrimitive( 
                                    m_pgdp->primitiveOffset( colPrim->getMapIndex() ) );
                            colLift = 1e-1F;
                        }
                        else if( m_is_aux_same_topo && getAccurate() && 
                                isSecondayAuxiliaryGeoNeeded() && m_intersect3 &&
                                solveRayCollision( properties.initpos, dir, m_intersect3, colUVW, &colPrim ) )
                        {
                            //cout << "\tCollision with start geo detected!!" << endl;
                            hasCollided = true;
                            // Get prim with same index but from final geo
                            colPrim = m_pgdp->getGEOPrimitive( 
                                    m_pgdp->primitiveOffset( colPrim->getMapIndex() ) );
                            colLift = 1e-1F;
                        }
                        else if( solveRayMinPoint( sample_pos,  m_bbox.sizeMax(),
                                    m_intersect, colUVW, dist, &colPrim) )
                        {
                            //cout << "\tMoving out from collision object!!" << endl;
                            hasCollided = true;
                            colLift = 1e-1F;
                        }
                    }

                    // Do collision threshold, at this point particle hasn't
                    // collided but is outside of the geo.
                    else if( m_col_threshold )
                    {
                        /*
                           float dist = 0;
                           if( solveRayMinPoint( sample_pos,  m_col_threshold * m_col_threshold,
                           m_intersect, colUVW, dist, &colPrim) 
                           && ( SYSfastRandom( m_seed ) < m_threshold_prob  ) )
                           {
                           hasCollided = true;
                           colLift = SYSsqrt( dist );
                           }
                           */
                    }
                }
                // Collider bbox is not valid, so check collision
                else if( !m_bbox.isValid() )
                {
                    if( solveRayCollision( properties.initpos, dir, m_intersect, colUVW, &colPrim ) )
                    {
                        hasCollided = true;
                        colLift = 1e-1F;
                    }
                    else if( m_is_aux_same_topo )
                    {
                        //if( properties.id == 4 )
                        //cout << "Testing against initial geo for particle: " << properties.id << endl;
                        dir =  sample_pos - properties.initpos;
                        //cout << "Miss collision check!!!: " << properties.id << endl;
                        //cout << "Init pos: " << properties.initpos << ", End pos: " << sample_pos
                            //<< ", Col vector: " << dir << endl;
                        if( m_intersect2 && solveRayCollision( properties.initpos, dir, m_intersect2, colUVW, &colPrim ) )
                        {
                            //if( properties.id == 4 )
                            //cout << "\tCollision with start geo detected!!" << endl;
                            hasCollided = true;
                            // Get prim with same index but from final geo
                            colPrim = m_pgdp->getGEOPrimitive( 
                                    m_pgdp->primitiveOffset( colPrim->getMapIndex() ) );
                            colLift = 1e-1F;
                        }
                        else if( getAccurate() && isSecondayAuxiliaryGeoNeeded() && m_intersect3 && 
                                solveRayCollision( properties.initpos, dir, m_intersect3, colUVW, &colPrim ) )
                        {
                            //if( properties.id == 4 )
                            //cout << "\tCollision with previous geo detected!!" << endl;
                            hasCollided = true;
                            // Get prim with same index but from final geo
                            colPrim = m_pgdp->getGEOPrimitive( 
                                    m_pgdp->primitiveOffset( colPrim->getMapIndex() ) );
                            colLift = 1e-1F;
                        }
                    }

                    /*
                       if( !hasCollided && m_col_threshold )
                       {
                       float dist = 0;
                       if( solveRayMinPoint( sample_pos,  m_col_threshold * m_col_threshold,
                       m_intersect, colUVW, dist, &colPrim) 
                       && ( SYSfastRandom( m_seed ) < m_threshold_prob  ) )
                       {
                       hasCollided = true;
                       colLift = SYSsqrt( dist );
                       }
                       }
                       */
                }
                // Evaluate collision normal and position
                if( hasCollided )
                {
                    if( m_has_N )
                    {
                        //if( !evaluateAttribAtPrim( colN, colPrim, colUVW, m_N_hnd.getAttribute( ) ) )
                        if( !evaluateAttribAtPrim( colN, colPrim, colUVW, m_pgdp->findPointAttribute( "N" ) ) )
                        {
                            std::cout << "Error doing col normal interpolation" << std::endl;
                            return false;
                        }
                    }
                    else
                        colPrim->evaluateNormalVector( colN, colUVW.x(), colUVW.y() );
                    UT_Vector4 evalColP;
                    colPrim->evaluateInteriorPoint( evalColP, colUVW.x(), colUVW.y(), colUVW.z() );
                    colP = evalColP;
                    //cout << "Collision point for particle " << properties.id << ": " << colP << endl;
                    // Add small lift to ensure point is not inside the prim
                    colP += colN * ( colLift + m_col_offset );
                    fixP = true;
                    // Get collision velocity
                    if( m_has_v )
                    {
                        if( !evaluateAttribAtPrim( colV, colPrim, colUVW, m_pgdp->findPointAttribute( "v" ) ) )
                        {
                            std::cout << "Error doing col vel interpolation" << std::endl;
                            std::cout << "Attribute for velocity: " <<  m_v_hnd.getAttribute( )->getName() << std::endl;
                            return false;
                        }
                        //cout << "Collision Vel for particle " << properties.id << ": " << colV << endl;
                    }
                }

                break;
            }
        default:
            break;
    }

    // Once collision detection has been performed, actually solve the collision
    if( hasCollided )
    {
        //colN.normalize();
        // Scale collision vel
        //cout << "Collision detected!!!!!" << endl;
        colV *= m_field_scale;
        switch ( getBehaviour() )
        {
            case PASSTHROUGH:
                break;
            case KILL:
                properties.state |= DEATH;
                properties.state &= ~MOVING;
                break;
            case BOUNCE:
                // Update vel and pos
                solveCollisionVel(properties, colN, m_col_bounciness, 
                        m_col_friction, m_seed, m_goalvel, m_col_roughness, &colV);
                //cout << "Vol val: " << vol_val << ", Gradient: " << colN << endl;
                //solveCollisionPos( properties.pos, colN, vol_val );
                if( fixP )
                    properties.pos = colP;
                break;
            case STICK:
                // Update pos and vel, stop particle
                //properties.pos(1) = groundHeight;
                //solveCollisionPos( properties.pos, colN, vol_val );
                if( fixP )
                    properties.pos = colP;
                //properties.vel.assign(0, 0, 0);
                properties.vel = colV;
                properties.state |= STUCK;
                properties.state &= ~MOVING;
                break;
        }
        properties.colN = colN;
        return true;
    }

    return false;
}


bool 
Field::isAuxiliaryGeoNeeded() const
{
    switch( m_type )
    {
        case Type::COLLISION:
            {
                switch( m_geo_type )
                {
                    case GeoType::POLY:
                        {
                            return true;
                            break;
                        }
                    default:
                        {
                            return false;
                        }
                }
                break;
            }
        default:
            {
                return false;
            }
    }
    return false;
}

bool 
Field::isSecondayAuxiliaryGeoNeeded() const
{
    switch( m_type )
    {
        case Type::COLLISION:
            {
                switch( m_geo_type )
                {
                    case GeoType::POLY:
                        {
                            return true;
                            break;
                        }
                    default:
                        {
                            return false;
                        }
                }
                break;
            }
        default:
            {
                return false;
            }
    }
    return false;
}

bool 
Field::releaseField ( const unsigned sample, const bool force )
{
    if( !m_isTimeDep && !force )
        return true;
    if ( !m_accurate && sample < m_substeps && !force )
        return true;

    //std::cout << "Release field" << std::endl;
    // TODO: Make a function tha checks if geo for the field is available, if not the
    // node will be in warning state and the field wont be used. The idea is to
    // avoid a possible crash

    if( m_pgdp_hnd.isValid( ) )
    {
        if( m_pgdp_hnd.getPreserveRequest() )
            m_pgdp_hnd.removePreserveRequest();
        m_pgdp_hnd.unlock( m_pgdp );
        m_pgdp_hnd = GU_ConstDetailHandle();
        m_pgdp = 0;
        if( m_intersect )
            m_intersect->init();
    }
    if( m_pgdp_aux1_hnd.isValid( ) )
    {
        if( m_pgdp_aux1_hnd.getPreserveRequest() )
            m_pgdp_aux1_hnd.removePreserveRequest();
        m_pgdp_aux1_hnd.unlock( m_pgdp_aux1 );
        m_pgdp_aux1_hnd = GU_ConstDetailHandle();
        m_pgdp_aux1 = 0;
        if( m_intersect2 )
            m_intersect2->init();
    }
    if( m_pgdp_aux2_hnd.isValid( ) )
    {
        if( m_pgdp_aux2_hnd.getPreserveRequest() )
            m_pgdp_aux2_hnd.removePreserveRequest();
        m_pgdp_aux2_hnd.unlock( m_pgdp_aux2 );
        m_pgdp_aux2_hnd = GU_ConstDetailHandle();
        m_pgdp_aux2 = 0;
        if( m_intersect3 )
            m_intersect3->init();
    }

    return true;

}

bool 
Field::getBBox ( UT_BoundingBox &bbox )
{
    return m_pgdp->getBBox( &bbox );
}
