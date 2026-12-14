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
    * Last Change: May 22, 2020 - 17:36 PM.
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
#include <GEO/GEO_PointTree.h>

#include <TS/TS_Expression.h>

#include <UT/UT_String.h>
#include <UT/UT_Thread.h>
#include <UT/UT_Version.h>
#include <UT/UT_Ramp.h>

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


    // FIXME: For collisions this is not working, the menu type is different, it
    // has Volume SDF and Volume FOG, while other fields have only Volume. 
    // Also collisions doesnt have Point Cloud mode.
    switch( type_hint ) {
        case 0: 
            // Autodetect
            // Has Volumes
            if ( type == GA_PRIMVOLUME ) {
                GU_PrimVolume *volume = ( GU_PrimVolume* ) prim;
                if ( volume->isSDF( ) )
                    return GeoType::SDF;
                GA_ROHandleS name(mygdp->findPrimitiveAttribute("name"));
                if(name.isValid()) {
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
            else if ( type == GA_PRIMVDB )  {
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

        case 1:
            // Volumes
            if( !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMVOLUME ) )
                    && !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMVDB ) ) )
                return GeoType::GEO_NOT_SUPPORTED;
            // Has Volumes
            if ( type == GA_PRIMVOLUME ) {
                GU_PrimVolume *volume = ( GU_PrimVolume* ) prim;
                if ( volume->isSDF( ) )
                    return GeoType::SDF;
                GA_ROHandleS name(mygdp->findPrimitiveAttribute("name"));
                if(name.isValid() ) {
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
            else if ( type == GA_PRIMVDB )  {
                GU_PrimVDB *vdb = ( GU_PrimVDB* ) prim;
                if ( vdb->isSDF( ) )
                    return GeoType::SDF;
                if( vdb->getTupleSize( ) > 1 )
                    return GeoType::FOG;
                GA_ROHandleS name(mygdp->findPrimitiveAttribute("name"));
                if(name.isValid()) {
                    UT_String vol_name(name.get(vdb->getMapOffset()));
                    if (vol_name.isstring()) {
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
            else
                return GeoType::GEO_NOT_SUPPORTED;

            break;
        case 2: 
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
        case 3: 
                // Metaballs
                if( !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMMETABALL ) ) )
                    return GeoType::GEO_NOT_SUPPORTED;
                else
                    return GeoType::META;

                break;
        case 4:
                // Point Cloud
                if( mygdp->getNumPrimitives() > 0 && !mygdp->containsPrimitiveType( GA_PrimitiveTypeId(GA_PRIMPART ) ) )
                    return GeoType::GEO_NOT_SUPPORTED;
                else
                    return GeoType::PTC;

                break;
        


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
    GU_PrimVolume *volume = 0;
    GU_PrimVDB *vdb = 0;
    GA_ROHandleS name(mygdp->findPrimitiveAttribute("name"));
    UT_String vol_name, vol_name_1;


    // If there is no prims, we have a point cloud and assume is force field
    // FIXME: mmmm no no, not assume this, expand it
    if( mygdp->getNumPrimitives() == 0 )
        return Type::FORCE;

    const GEO_Primitive *prim = mygdp->getGEOPrimitive(mygdp->primitiveOffset(0));
    const GEO_Primitive *prim_1 = mygdp->getGEOPrimitive(mygdp->primitiveOffset(1));
    if ( !prim )
        return Type::FIELD_NOT_SUPPORTED;
    const int primtype = prim->getTypeId().get();
    if ( primtype == GA_PRIMVOLUME )
    {
        volume = ( GU_PrimVolume* ) prim;
    }
    else
    {
        vdb = ( GU_PrimVDB* ) prim;
    }
    if( name.isValid() )
    {
        vol_name.harden(name.get( mygdp->primitiveOffset( 0 ) ));
        vol_name_1.harden(name.get( mygdp->primitiveOffset( 1 ) ));
    }

    const GeoType type  = getGeoType( mygdp );
    if( type == GeoType::GEO_NOT_SUPPORTED )
        return Type::FIELD_NOT_SUPPORTED;

    //std::cout << "Field geo type: " << int( type ) << std::endl;


    if ( type ==  GeoType::SDF)
    {
        std::cout << "Guess SDF field type" << std::endl;
        if( name.isValid() )
        {
            if( !vol_name_1 )
                return Type::COLLISION; // Cant guess from first vol, and there is no secondary vols, so return collision field by default
            // Cant guess from first vol, use second:
            else if( vol_name_1 == "collisionvel.x" )
                return Type::COLLISION;
            else if( vol_name_1 == "force.x" )
                return Type::FORCE;
            else if( vol_name_1 == "vel.x" )
                return Type::ADVECT;
        }
        else
            return Type::COLLISION; // Cant guess from name, so return collision field by default
    }
    else if ( type == GeoType::FOG )
    {
        //std::cout << "Guess FOG field type" << std::endl;
        if( name.isValid() )
        {
            //std::cout << "Check first prim name for fog vol " << std::endl;
            // First look into first prim
            if( vol_name == "force" )
                return Type::FORCE;
            else if( vol_name == "vel" )
                return Type::ADVECT;
            else if( vol_name == "drag" )
                return Type::DRAG;
            else if( vol_name == "kill" )
                return Type::KILL;
            else if( vol_name == "density" || !vol_name_1 )
                return Type::DENSITY; // Cant guess from first vol, and there is no secondary vols, so return density field by default
            // Cant guess from first vol, use second:
            else if( vol_name_1 == "force.x" )
                return Type::FORCE;
            else if( vol_name_1 == "vel.x" )
                return Type::ADVECT;
        }
        else
            return Type::DENSITY; // Cant guess from name, so return density field by default

    }
    else if ( type == GeoType::META || type == GeoType::PTC)
    {
        // Metaballs by defautl are considered density fields
        if( m_force_ref.isValid() )
            return Type::FORCE;
        else if( m_v_ref.isValid() )
            return Type::ADVECT;
        else if( m_drag_ref.isValid() )
            return Type::DRAG;
        else if( m_kill_ref.isValid() )
            return Type::KILL;
        else
            return Type::DENSITY;
    }
    else if ( type == GeoType::POLY )
    {
        // Polygons by default are considered kill fields
        if( m_force_ref.isValid() )
            return Type::FORCE;
        else if( m_v_ref.isValid() )
            return Type::ADVECT;
        else if( m_drag_ref.isValid() )
            return Type::DRAG;
        else
            return Type::KILL;
    }

    return Type::FIELD_NOT_SUPPORTED;
}

OverallType 
Field::getOverallType ( Type type )
{
    if( type == Type::DENSITY || type == Type::COLLISION || type == Type::FORCE || 
            type == Type::ADVECT || type == Type::DRAG || type == Type::TARGET )
        return OverallType::MOTION;
    else if( type == Type::KILL )
        return OverallType::STATE;
    else
        return OverallType::NONE;

}

Field::Field( int substeps, double tinc )
: m_pgdp( 0 ), m_pgdp_aux1( 0 ), m_pgdp_aux2( 0 ), m_type( Type::FIELD_NOT_SUPPORTED ), 
    m_sopnode( 0 ), m_mean_vol_prim( 0 ), m_has_vector_vols( false ), m_force_field_invert(false), 
    m_mballs_expr( 0 ), m_has_v( false ), m_intersect( 0 ), m_intersect2( 0 ), m_intersect3( 0 ), 
    m_fieldgrp( 0 ), m_fieldvelgrp( 0 ), m_field_scale( 1 ), m_isvalid( false ), 
    m_isTimeDep( false ), m_is_aux_same_topo( false ), 
    m_pgdp_hnd( GU_DetailHandle() ), m_pgdp_aux1_hnd( GU_DetailHandle() ), 
    m_pgdp_aux2_hnd( GU_DetailHandle() ), m_tinc( tinc ), m_substeps( substeps )
{
    m_mean_vector_vol_prims[0] = m_mean_vector_vol_prims[1] = m_mean_vector_vol_prims[2] = 0;

}



Field::Field(GU_ConstDetailHandle gdpHnd, Type field_type, int type_hint,
                const char* primgrp, const char* primvelgrp, int substeps, double tinc)
: m_pgdp( 0 ), m_pgdp_aux1( 0 ), m_pgdp_aux2( 0 ), m_type(field_type), m_sopnode( 0 ),
    m_mean_vol_prim( 0 ), m_has_vector_vols(false), m_force_field_invert(false), 
    m_mballs_expr( 0 ), m_has_v( false ), m_intersect( 0 ), m_intersect2( 0 ), m_intersect3( 0 ), 
    m_fieldgrp( 0 ), m_fieldvelgrp( 0 ), m_field_scale( 1 ), m_isvalid( false ), 
    m_isTimeDep( false ), m_is_aux_same_topo( false ), 
    m_pgdp_hnd( gdpHnd ), m_pgdp_aux1_hnd( GU_DetailHandle() ),
    m_pgdp_aux2_hnd( GU_DetailHandle() ), m_tinc( tinc ), m_substeps( substeps )
{
    m_mean_vector_vol_prims[0] = m_mean_vector_vol_prims[1] = m_mean_vector_vol_prims[2] = 0;
    if( !m_pgdp_hnd.isValid( ) )
    {
        m_type = Type::FIELD_NOT_SUPPORTED;
        return;
    }
    m_pgdp_hnd.addPreserveRequest();
    //m_pgdp = m_pgdp_hnd.readLock();
    m_pgdp = m_pgdp_hnd.gdp();
    if( !m_pgdp )
    {
        //m_pgdp_hnd.unlock( m_pgdp );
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

    m_geo_type = getGeoType( m_pgdp, type_hint );

    // If user don't set type explicitly, guessed it from geo.
    if( m_type == Type::FIELD_NOT_SUPPORTED )
        m_type = guessFieldType( m_pgdp );
    m_overalltype = getOverallType( m_type );
    //std::cout << "Guessed field type: " << int(m_type) << std::endl;

    // Save groups
    if( primgrp )
        setFieldGroup( primgrp );
    if( primvelgrp )
        setFieldVelGroup( primvelgrp );

    // Validate field
    if( !validateField() )
    {
        std::cerr << "Field not validated" << std::endl;
        m_enable = false;
        m_type = Type::FIELD_NOT_SUPPORTED;
        m_geo_type = GeoType::GEO_NOT_SUPPORTED;
        return;
    }

    // Get field mean primitives
    if( !getFieldData() )
    {
        std::cerr << "Field cant grab data" << std::endl;
        m_isvalid = false;
        m_type = Type::FIELD_NOT_SUPPORTED;
        m_geo_type = GeoType::GEO_NOT_SUPPORTED;
    }
    // Get BBox
    calculateBBox();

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
        // No unlock(): the geometry is taken with gdp(), never readLock(), and
        // unlocking a handle that isn't locked corrupts its lock count.
        m_pgdp_hnd = GU_ConstDetailHandle();
        m_pgdp = 0;
        m_point_tree.clear();
    }
    if( m_pgdp_aux1_hnd.isValid( ) )
    {
        if( m_pgdp_aux1_hnd.getPreserveRequest() )
            m_pgdp_aux1_hnd.removePreserveRequest();
        m_pgdp_aux1_hnd = GU_ConstDetailHandle();
        m_pgdp_aux1 = 0;
    }
    if( m_pgdp_aux2_hnd.isValid( ) )
    {
        if( m_pgdp_aux2_hnd.getPreserveRequest() )
            m_pgdp_aux2_hnd.removePreserveRequest();
        m_pgdp_aux2_hnd = GU_ConstDetailHandle();
        m_pgdp_aux2 = 0;
    }

}


bool
Field::validateField()
{
    m_isvalid = false;

    // If field setup failed
    //std::cout << "Field type: " << int(m_type) << ", Geo type: " << int(m_geo_type) << std::endl;
    if( m_type == Type::FIELD_NOT_SUPPORTED || m_geo_type == GeoType::GEO_NOT_SUPPORTED )
        return false;

    // Fields incompatibility
    //Type guessed_type = guessFieldType(m_pgdp);
    //std::cout << "Guessed field: " << int(guessed_type) << std::endl;
    //if( guessed_type == Type::FIELD_NOT_SUPPORTED )
        //return  m_isvalid;
    //if( guessed_type == Type::COLLISION && m_type != Type::COLLISION )
        //return m_isvalid;

    // Geo type incompatibility
    //if( m_geo_type == GeoType::META && m_type == Type::ADVECT )
        //return m_isvalid;

    //if( m_geo_type == GeoType::POLY && m_type != Type::COLLISION )
        //return m_isvalid;
    if( m_geo_type == GeoType::PTC && m_type == Type::COLLISION )
        return m_isvalid;

    m_isvalid = true;
    return true;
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
Field::isEnable(  ) const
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
Field::getSeed(  ) const
{
    return m_seed;
}

void 
Field::setGoalVel( float goalvel )
{
    m_goalvel = goalvel;
}

float
Field::getGoalVel(  ) const
{
    return m_goalvel;
}

void 
Field::setAccurate( bool accurate )
{
    m_accurate = accurate;
}

bool 
Field::getAccurate(  ) const
{
    return m_accurate;
}

void 
Field::setInvert( bool invert )
{
    m_invert = invert;
}

bool 
Field::getInvert(  ) const
{
    return m_invert;
}

void 
Field::setBehaviour( int type )
{
    m_behaviour = type;
}

int
Field::getBehaviour(  ) const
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
    m_fieldgrp.harden( grpname );
}

const char*
Field::getFieldGroup(  ) const
{
    return m_fieldgrp.buffer();
}

void 
Field::setFieldVelGroup( const char *grpname )
{
    m_fieldvelgrp.harden( grpname );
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

    // Load aux gdp if needed
    if( needAuxGdp && auxContext1)
    {
        if( m_pgdp_hnd.isValid() ) {
            //std::cout << "\t\t\tReuse field geo for auxiliary geo at time: " << auxContext1->getFloatFrame() << std::endl;
            m_pgdp_aux1_hnd = m_pgdp_hnd;
            m_pgdp_aux1 =m_pgdp;

        }
        else {
            //std::cout << "\t\t\tLoad auxiliary geo at time: " << auxContext1->getFloatFrame() << std::endl;
            m_pgdp_aux1_hnd = m_sopnode->getCookedGeoHandle( const_cast<OP_Context&>( *auxContext1 ) );
            if( !m_pgdp_aux1_hnd.isValid( ) )
            {
                return false;
            }
            m_pgdp_aux1_hnd.addPreserveRequest();
            //m_pgdp_aux1 = m_pgdp_aux1_hnd.readLock();
            m_pgdp_aux1 = m_pgdp_aux1_hnd.gdp();
            if( !m_pgdp_aux1 )
            {
                //m_pgdp_aux1_hnd.unlock( m_pgdp_aux1 );
                m_pgdp_aux1_hnd.removePreserveRequest();
                m_pgdp_aux1_hnd = GU_ConstDetailHandle();
                return false;
            }
        }
    }

    // Load aux 2 gdp if needed
    // Usually Aux 2 geo is sampled in between  aux1 and the default collision
    // geo, which is usually at the end of the sample.
    if( needAuxGdp && auxContext2)
    {
        //std::cout << "\t\t\tLoad secondary auxiliary geo at time: " << auxContext2->getFloatFrame() << std::endl;
        m_pgdp_aux2_hnd = m_sopnode->getCookedGeoHandle( const_cast<OP_Context&>( *auxContext2 ) );
        if( !m_pgdp_aux2_hnd.isValid( ) ) {
            return false;
        }
        m_pgdp_aux2_hnd.addPreserveRequest();
        //m_pgdp_aux2 = m_pgdp_aux2_hnd.readLock();
        m_pgdp_aux2 = m_pgdp_aux2_hnd.gdp();
        if( !m_pgdp_aux2 ) {
            //m_pgdp_aux2_hnd.unlock( m_pgdp_aux2 );
            m_pgdp_aux2_hnd.removePreserveRequest();
            m_pgdp_aux2_hnd = GU_ConstDetailHandle();
            return false;
        }
    }

    // Cook field geo for given context
    //std::cout << "\t\t\tLoad collision geo at time: " << context.getFloatFrame() << std::endl;
    m_pgdp_hnd = m_sopnode->getCookedGeoHandle( const_cast<OP_Context&>( context ) );
    if( !m_pgdp_hnd.isValid( ) )
    {
        return false;
    }
    m_pgdp_hnd.addPreserveRequest();
    //m_pgdp = m_pgdp_hnd.readLock();
    m_pgdp = m_pgdp_hnd.gdp();
    if( !m_pgdp )
    {
        //m_pgdp_hnd.unlock( m_pgdp );
        m_pgdp_hnd.removePreserveRequest();
        m_pgdp_hnd = GU_ConstDetailHandle();
        return false;
    }

    // DEBUG geo:
    //std::cout << "\t\t\t\tGrid collider height: " << m_pgdp->getPos3(0)(1) << std::endl;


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
            m_is_aux_same_topo = YAPSUtils::isSameTopology( m_pgdp, m_pgdp_aux1 );
        }
    }
    else
        return false;

    //std::cout << "\t\t\tAll loaded for collision geo" << std::endl;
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
        m_pgdp_aux1_hnd = GU_DetailHandle();
        return false;
    }

    calculateBBox2();

    // Flag for same topo
    m_is_aux_same_topo = YAPSUtils::isSameTopology( m_pgdp, m_pgdp_aux1 );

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
        m_pgdp_aux2_hnd = GU_DetailHandle();
        return false;
    }

    calculateBBox2();

    // Flag for same topo
    m_is_aux_same_topo = YAPSUtils::isSameTopology( m_pgdp, m_pgdp_aux2 );

    return m_pgdp_aux1 != 0;
}

    const GEO_Primitive* 
Field::getCollisionVolumePrimitive(  )
{
    const GEO_Primitive *prim = 0;

    if( !isValid( ) )
        return 0;

    if( m_geo_type == GeoType::SDF ||  m_geo_type == GeoType::FOG )
    {
        GOP_Manager manager;
        const GA_PrimitiveGroup *fieldgrp = 0;

        if( m_fieldgrp.isstring() )
            fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );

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
Field::getDensityVolumePrimitive( const char* alt_name  )
{
    const GEO_Primitive *prim = 0;

    if( !isValid( ) )
        return 0;

    if( m_geo_type == GeoType::SDF ||  m_geo_type == GeoType::FOG )
    {
        GOP_Manager manager;
        const GA_PrimitiveGroup *fieldgrp = 0;

        if( m_fieldgrp.isstring() )
            fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );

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
                            if( alt_name && ( vol_name == alt_name ) )
                                return prim;
                            if( vol_name == "density" )
                                return prim;
                        }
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

bool
Field::getVelocityVolumePrimitive( const GEO_Primitive *prims[], bool get_first_if_no_name)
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
            fieldvelgrp  = manager.parsePrimitiveGroups( m_fieldvelgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );

        GA_ROHandleS name(m_pgdp->findPrimitiveAttribute("name"));
        if(name.isValid())
        {
            const GEO_Primitive *prim;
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
            fieldvelgrp  = manager.parsePrimitiveGroups( m_fieldvelgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );

        GA_ROHandleS name(m_pgdp->findPrimitiveAttribute("name"));
        if(name.isValid())
        {
            const GEO_Primitive *prim;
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
    // reset mean prims
    m_mean_vol_prim = 0;
    m_mean_vector_vol_prims[0] = m_mean_vector_vol_prims[1] = m_mean_vector_vol_prims[2] = 0;
    m_has_vector_vols = false;

    // Number of threads used by the particle system:
    //UT_ThreadFarm pool;
    //m_nthreads = pool.getEntries();
    //cout << "Number of threads: " << m_nthreads << endl;

    switch( m_type )
    {
        case Type::COLLISION : {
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
                                m_has_vector_vols = true;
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
                                m_has_vector_vols = true;
                            break;
                        }
                    case GeoType::META :
                        {
                            // Metaballs collisions
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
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
                            // TODO: make this smarter, as the look at the
                            // refresh and release methods, data is preserved
                            // across aux geo, intersect data should do the
                            // same.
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
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                                if( m_pgdp_aux1 )
                                    fieldgrp2 = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp_aux1 ) );
                                if( m_pgdp_aux2 )
                                    fieldgrp3 = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp_aux2 ) );
                            }
                            // Reuse cur cache if possible 
                            // Aux2 and next current are  always rebuilt.
                            bool use_cur_cache = false;

                            //std::cout << "\t\t\tCan reuse Intersect cache for current geo? " << m_intersect->validForDetail( m_pgdp_aux1 ) << std::endl;
                            if(  m_pgdp_aux1 &&  m_intersect && m_intersect->validForDetail( m_pgdp_aux1 )  ) {
                                if( !m_intersect->isEmpty() ) {
                                    //std::cout << "\t\t\tReuse Intersect cache from current geo in Aux 1" << std::endl;
                                    m_intersect2 = m_intersect;
                                    use_cur_cache = true;
                                }
                                else
                                    m_intersect2->init( m_pgdp_aux1, fieldgrp2 );
                            }
                            else
                                m_intersect2->init( m_pgdp_aux1, fieldgrp2 );
                            //if( m_pgdp_aux1_hnd.isValid() )
                                    //m_intersect2->init( m_pgdp_aux1, fieldgrp2 );

                            if( m_pgdp_aux2_hnd.isValid() )
                                    m_intersect3->init( m_pgdp_aux2, fieldgrp3 );

                            if( use_cur_cache )
                                m_intersect = new GU_RayIntersect( m_pgdp, fieldgrp );
                            else
                                m_intersect->init( m_pgdp, fieldgrp );
                            m_intersect->init( m_pgdp, fieldgrp );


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

        case Type::FORCE : {
                //std::cout << "Try to get field data for a force field "  << std::endl;
                switch( m_geo_type )
                {
                    case GeoType::SDF :
                        {
                            // SDF force field
                            // SDF used to check if particles are inside and
                            // possible distance to surface for decay
                            m_mean_vol_prim = getCollisionVolumePrimitive(  );
                            if( m_mean_vol_prim )
                            {
                                if( m_mean_vol_prim->getTypeId() == GA_PRIMVOLUME )
                                {
                                    m_mean_vol_is_vdb = false;
                                }
                                else if( m_mean_vol_prim->getTypeId() == GA_PRIMVDB )
                                {
                                    m_mean_vol_is_vdb = true;
                                }
                            }
                            if( !getForceVolumePrimitive( m_mean_vector_vol_prims ) )
                                return false;
                            m_has_vector_vols = true;
                            if( m_mean_vector_vol_prims[0]->getTypeId() == GA_PRIMVOLUME )
                            {
                                m_mean_vector_vol_is_vdb  = false;
                            }
                            else if( m_mean_vector_vol_prims[0]->getTypeId() == GA_PRIMVDB )
                            {
                                m_mean_vector_vol_is_vdb   = true;
                            }
                            break;
                        }
                    case GeoType::FOG :
                        {
                            // FOG force field
                            // Density volume or force volume used as mask to
                            // scale force effect
                            m_mean_vol_prim = getDensityVolumePrimitive( "force" );
                            if( m_mean_vol_prim )
                            {
                                if( m_mean_vol_prim->getTypeId() == GA_PRIMVOLUME )
                                {
                                    m_mean_vol_is_vdb = false;
                                }
                                else if( m_mean_vol_prim->getTypeId() == GA_PRIMVDB )
                                {
                                    m_mean_vol_is_vdb = true;
                                }
                            }
                            if( !getForceVolumePrimitive( m_mean_vector_vol_prims ) )
                                return false;
                            m_has_vector_vols = true;
                            if( m_mean_vector_vol_prims[0]->getTypeId() == GA_PRIMVOLUME )
                            {
                                m_mean_vector_vol_is_vdb  = false;
                            }
                            else if( m_mean_vector_vol_prims[0]->getTypeId() == GA_PRIMVDB )
                            {
                                m_mean_vector_vol_is_vdb   = true;
                            }
                            //std::cout << "Has mask vol: " << m_mean_vol_prim << ", vector vols: " << m_has_vector_vols << std::endl;
                            break;
                        }
                    case GeoType::META :
                        {
                            // Metaballs collisions
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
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
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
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
                            // Point cloud field
                            m_point_tree.build(m_pgdp);
                            m_point_tree.buildIfNeeded();

                            // Check needed attributes
                            m_force_ref = m_pgdp->findPointAttribute( "force" );
                            if( m_force_ref.isValid( ) )
                                m_force_hnd.bind( m_force_ref.getAttribute( ) );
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
        case Type::ADVECT :
            {
                switch( m_geo_type )
                {
                    case GeoType::SDF :
                        {
                            // SDF Vel not supported
                            m_mean_vol_prim = getCollisionVolumePrimitive(  );
                            if( m_mean_vol_prim )
                            {
                                if( m_mean_vol_prim->getTypeId() == GA_PRIMVOLUME )
                                {
                                    m_mean_vol_is_vdb = false;
                                }
                                else if( m_mean_vol_prim->getTypeId() == GA_PRIMVDB )
                                {
                                    m_mean_vol_is_vdb = true;
                                }
                            }
                            if( !getVelocityVolumePrimitive( m_mean_vector_vol_prims ) )
                                return false;
                            //std::cout << "Velocity field got volumes" << std::endl;
                            m_has_vector_vols = true;
                            if( m_mean_vector_vol_prims[0]->getTypeId() == GA_PRIMVOLUME )
                            {
                                m_mean_vol_is_vdb = false;
                            }
                            else if( m_mean_vector_vol_prims[0]->getTypeId() == GA_PRIMVDB )
                            {
                                m_mean_vol_is_vdb = true;
                            }
                            break;
                        }
                    case GeoType::FOG :
                        {
                            // FOG vel field
                            m_mean_vol_prim = getDensityVolumePrimitive( "vel" );
                            if( m_mean_vol_prim )
                            {
                                if( m_mean_vol_prim->getTypeId() == GA_PRIMVOLUME )
                                {
                                    m_mean_vol_is_vdb = false;
                                }
                                else if( m_mean_vol_prim->getTypeId() == GA_PRIMVDB )
                                {
                                    m_mean_vol_is_vdb = true;
                                }
                            }
                            if( !getVelocityVolumePrimitive( m_mean_vector_vol_prims ) )
                                return false;
                            m_has_vector_vols = true;
                            if( m_mean_vector_vol_prims[0]->getTypeId() == GA_PRIMVOLUME )
                            {
                                m_mean_vol_is_vdb = false;
                            }
                            else if( m_mean_vector_vol_prims[0]->getTypeId() == GA_PRIMVDB )
                            {
                                m_mean_vol_is_vdb = true;
                            }
                            break;
                        }
                    case GeoType::META :
                        {
                            // Metaballs vels
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            m_mballs_expr = m_mballs.preCompute( const_cast<GU_Detail*>( m_pgdp ), 
                                    const_cast<GA_PrimitiveGroup*>(fieldgrp) );
                            if( !m_mballs_expr )
                                return false;
                            m_v_ref = m_pgdp->findPointAttribute( "v" );
                            if( m_v_ref.isValid( ) )
                            {
                                m_v_hnd.bind( m_v_ref.getAttribute( ) );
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
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            m_intersect->init( m_pgdp, fieldgrp );

                            m_v_ref = m_pgdp->findPointAttribute( "v" );
                            if( m_v_ref.isValid( ) )
                            {
                                m_v_hnd.bind( m_v_ref.getAttribute( ) );
                            }
                            else
                                return false;
                            break;
                        }
                    case GeoType::PTC :
                        {
                            // Point cloud field
                            m_point_tree.build(m_pgdp);
                            m_point_tree.buildIfNeeded();

                            // Check needed attributes
                            m_v_ref = m_pgdp->findPointAttribute( "v" );
                            if( m_v_ref.isValid( ) )
                            {
                                m_v_hnd.bind( m_v_ref.getAttribute( ) );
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
        case Type::DRAG :
            {
                //std::cout << "Try to get field data for a drag field" << std::endl;
                switch( m_geo_type )
                {
                    case GeoType::SDF :
                        {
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
                            break;
                        }
                    case GeoType::FOG :
                        {
                            // FOG drag field
                            //std::cout << "Drag field using fog volume" << std::endl;
                            m_mean_vol_prim = getDensityVolumePrimitive( "drag" );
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
                            // Metaballs vels
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            m_mballs_expr = m_mballs.preCompute( const_cast<GU_Detail*>( m_pgdp ), 
                                    const_cast<GA_PrimitiveGroup*>(fieldgrp) );
                            if( !m_mballs_expr )
                                return false;
                            m_drag_ref = m_pgdp->findPointAttribute( "drag" );
                            if( m_drag_ref.isValid( ) )
                            {
                                m_drag_hnd.bind( m_drag_ref.getAttribute( ) );
                            }
                            break;
                        }
                    case GeoType::POLY :
                        {
                            // Polygons drag field
                            // Create intersect cache
                            if( !m_intersect )
                                m_intersect = new GU_RayIntersect();
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            m_intersect->init( m_pgdp, fieldgrp );

                            m_drag_ref = m_pgdp->findPointAttribute( "drag" );
                            if( m_drag_ref.isValid( ) )
                            {
                                m_drag_hnd.bind( m_drag_ref.getAttribute( ) );
                            }
                            break;
                        }
                    case GeoType::PTC :
                        {
                            // Point cloud drag field
                            m_point_tree.build(m_pgdp);
                            m_point_tree.buildIfNeeded();

                            // Check needed attributes
                            m_drag_ref = m_pgdp->findPointAttribute( "drag" );
                            if( m_drag_ref.isValid( ) )
                            {
                                m_drag_hnd.bind( m_drag_ref.getAttribute( ) );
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
        case Type::KILL :
            {
                //std::cout << "Try to get field data for a kill field" << std::endl;
                switch( m_geo_type )
                {
                    case GeoType::SDF :
                        {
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
                            break;
                        }
                    case GeoType::FOG :
                        {
                            // FOG kill field
                            //std::cout << "Kill field using fog volume" << std::endl;
                            m_mean_vol_prim = getDensityVolumePrimitive( "kill" );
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
                            // Metaballs vels
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            m_mballs_expr = m_mballs.preCompute( const_cast<GU_Detail*>( m_pgdp ), 
                                    const_cast<GA_PrimitiveGroup*>(fieldgrp) );
                            if( !m_mballs_expr )
                                return false;
                            m_kill_ref = m_pgdp->findPointAttribute( "kill" );
                            if( m_kill_ref.isValid( ) )
                            {
                                m_kill_hnd.bind( m_kill_ref.getAttribute( ) );
                            }
                            else
                                return false;
                            break;
                        }
                    case GeoType::POLY :
                        {
                            // Polygons drag field
                            // Create intersect cache
                            if( !m_intersect )
                                m_intersect = new GU_RayIntersect();
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            m_intersect->init( m_pgdp, fieldgrp );

                            m_kill_ref = m_pgdp->findPointAttribute( "kill" );
                            if( m_kill_ref.isValid( ) )
                            {
                                m_kill_hnd.bind( m_kill_ref.getAttribute( ) );
                            }
                            else
                                return false;
                            break;
                        }
                    case GeoType::PTC :
                        {
                            // Point cloud drag field
                            m_point_tree.build(m_pgdp);
                            m_point_tree.buildIfNeeded();

                            // Check needed attributes
                            m_kill_ref = m_pgdp->findPointAttribute( "kill" );
                            if( m_kill_ref.isValid( ) )
                            {
                                m_kill_hnd.bind( m_kill_ref.getAttribute( ) );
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
        case Type::DENSITY :
            {
                //std::cout << "Try to get field data for a density field" << std::endl;
                switch( m_geo_type )
                {
                    case GeoType::SDF :
                        {
                            // SDF density field
                            //std::cout << "Drag field using fog volume" << std::endl;
                            m_mean_vol_prim = getCollisionVolumePrimitive( );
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
                    case GeoType::FOG :
                        {
                            // FOG density field
                            //std::cout << "Drag field using fog volume" << std::endl;
                            m_mean_vol_prim = getDensityVolumePrimitive( "drag" );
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
                            // Metaballs density
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldgrp = 0;

                            if( m_fieldgrp.isstring() )
                                fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            m_mballs_expr = m_mballs.preCompute( const_cast<GU_Detail*>( m_pgdp ), 
                                    const_cast<GA_PrimitiveGroup*>(fieldgrp) );
                            if( !m_mballs_expr )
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
            // TODO: add target field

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
        fieldgrp = manager.parsePrimitiveGroups( m_fieldgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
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
        buf2.sprintf( "%*cIf you are not using them but have named volumes, check that names are actually supported for the field type. Check YAPS help.\n", indent+2, ' ' );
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
                            fieldvelgrp = manager.parsePrimitiveGroups( m_fieldvelgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            if( !fieldvelgrp || !fieldvelgrp->entries() )
                            {
                                buf2.sprintf( "%*cWARNING: group %s is empty\n", indent+4, ' ', m_fieldgrp.buffer() );
                                buf += buf2;
                            }
                        }
                        if( m_has_vector_vols )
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
                        UT_String volume_types ( m_type == Type::FORCE ? "Force" : "Velocity" );
                        if ( m_mean_vol_prim )
                        {
                            if( name.isValid() )
                            {
                                buf2.sprintf( "%*c%*c- Volume mask primitive: %d ( %s )\n",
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
                        }
                        // Velocity volumes
                        if( m_fieldvelgrp.length( ) )
                        {
                            buf2.sprintf( "%*c- Using group %s for velocity volumes\n", 
                                    indent+2, ' ', m_fieldvelgrp.buffer() );
                            buf += buf2;
                            GOP_Manager manager;
                            const GA_PrimitiveGroup *fieldvelgrp = 0;
                            fieldvelgrp = manager.parsePrimitiveGroups( m_fieldvelgrp,  GOP_Manager::GroupCreator ( m_pgdp  ) );
                            if( !fieldvelgrp || !fieldvelgrp->entries() )
                            {
                                buf2.sprintf( "%*cWARNING: group %s is empty\n", indent+4, ' ', m_fieldgrp.buffer() );
                                buf += buf2;
                            }
                        }
                        if( m_has_vector_vols )
                        {
                            if( name.isValid( ) )
                                buf2.sprintf( "%*c%*c- %s volume primitives: %d %d %d ( %s, %s, %s )\n",
                                        indent, ' ', 2, ' ',
                                        volume_types.buffer(),
                                        (int)m_mean_vector_vol_prims[0]->getMapIndex(), 
                                        (int)m_mean_vector_vol_prims[1]->getMapIndex(),
                                        (int)m_mean_vector_vol_prims[2]->getMapIndex(),
                                        name.get(m_mean_vector_vol_prims[0]->getMapOffset()),
                                        name.get(m_mean_vector_vol_prims[1]->getMapOffset()),
                                        name.get(m_mean_vector_vol_prims[2]->getMapOffset())
                                        );
                            else
                                buf2.sprintf( "%*c%*c- %s volume primitives: %d %d %d\n ",
                                        indent, ' ', 2, ' ',
                                        volume_types.buffer(),
                                        (int)m_mean_vector_vol_prims[0]->getMapIndex(), 
                                        (int)m_mean_vector_vol_prims[1]->getMapIndex(),
                                        (int)m_mean_vector_vol_prims[2]->getMapIndex()
                                        );
                        }
                        else
                        {
                            buf2 += "\t- Error getting volumes from field\n";
                            buf += buf2;
                            break;
                        }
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
                switch( m_type )
                {
                    // Force and advect fields uses the vector columes as main
                    // volumes to calculate the bbox.
                    // Any other field uses the main vol.
                    case Type::FORCE: case Type::ADVECT:
                        {
                            if( !m_mean_vector_vol_prims[0] )
                            {
                                m_bbox.makeInvalid();
                            }
                            if( !m_mean_vector_vol_prims[0]->getBBox( &m_bbox ) )
                                m_bbox.makeInvalid();
                            break;
                        }
                    default:
                        {
                            if( !m_mean_vol_prim )
                            {
                                m_bbox.makeInvalid();
                            }
                            if( !m_mean_vol_prim->getBBox( &m_bbox ) )
                                m_bbox.makeInvalid();
                            break;

                        }
                }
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

bool 
Field::getBBox ( UT_BoundingBox &bbox )
{
    //if( m_type == Type::COLLISION && m_geo_type == GeoType::POLY && m_pgdp_aux1_hnd.isValid() )
        //return m_pgdp_aux1->getBBox( &bbox );
    //else
        //return m_pgdp->getBBox( &bbox );
        ////bbox = m_bbox;
    //if( m_pgdp_aux1_hnd.isValid()) {
        //std::cout << "BBox from aux geo" << std::endl;
        //return m_pgdp_aux1->getBBox( &bbox );
    //}
    if( m_pgdp_hnd.isValid()) {
        //std::cout << "BBox from aux geo" << std::endl;
        //std::cout << "\t\t\t\tGrid collider height: " << m_pgdp->getPos3(0)(1) << std::endl;
        return m_pgdp->getBBox( &bbox );
    }
    return false;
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
Field::solveField( ParticleProperties &properties )
{
    switch( m_type )
    {
        case Type::COLLISION :
            return solveFieldCollision( properties );
            break;

        case Type::FORCE :
            return solveForceField( properties );
            break;

        case Type::ADVECT :
            return solveAdvectField( properties );
            break;
        case Type::DRAG :
            return solveDragField( properties );
            break;
        case Type::KILL :
            return solveKillField( properties );
            break;
        case Type::DENSITY :
            return solveDensityField( properties );
            break;

        default:
            return false;
    }

    return false;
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
    UT_Vector3 colUVW( 0, 0, 0 );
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
                        // Same sign as the Houdini volume branch: sample
                        // against the surface pushed out by the offset.
                        sample_pos += colN * -m_col_offset;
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
                if( hasCollided && m_has_vector_vols )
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

                // VDB colliders: when the step started outside, place the particle
                // where the step [initpos, pos] crosses the surface and take the
                // normal there. Projecting from the end position (as for Houdini
                // volumes) fails on narrow-band level sets: deeper than the band,
                // values are a constant -background, so the gradient is zero and
                // the distance is clamped, and near the band's inner edge both are
                // unreliable. Particles that started inside keep the old projection.
                bool colPOnStep = false;
                if( hasCollided && vol_val < 0 && m_mean_vol_is_vdb )
                {
                    GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                    // "Outside" includes the collision offset (inflated surface)
                    UT_Vector3 outside( properties.initpos );
                    UT_Vector3 inside( properties.pos );
                    if( vdb->getValueF( outside ) * inv >= m_col_offset )
                    {
                        for( int it = 0; it < 20; it++ )
                        {
                            UT_Vector3 mid( ( outside + inside ) * 0.5f );
                            if( vdb->getValueF( mid ) * inv >= m_col_offset )
                                outside = mid;
                            else
                                inside = mid;
                        }
                        colN = vdb->getGradient( inside ) * inv;
                        if( colN.length2() < 1e-12f )
                            colN = properties.initpos - properties.pos; // back along the motion
                        colN.normalize();
                        colP = outside;
                        colPOnStep = true;
                        fixP = true;
                    }
                }

                // Get collision position
                if( hasCollided &&  vol_val < 0 && !colPOnStep )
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
                if( hasCollided && m_has_vector_vols )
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
                    //std::cout << "Particle detected inside poly BBox" << std::endl;
                    if( YAPSUtils::solveRayCollision( properties.initpos, dir, m_intersect, colUVW, &colPrim ) )
                    {
                        //std::cout << "Collision detected!" << std::endl;
                        hasCollided = true;
                        colLift = 1e-1F;
                    }
                    else if( YAPSUtils::solveRayIsInside( sample_pos, m_intersect ) )
                    {
                        // Particle is inside so we have a miss collision
                        // check
                        // Check collision with initial shape if topologies
                        // are the "same"
                        dir =  sample_pos - properties.initpos;
                        float dist = 0;
                        if( m_is_aux_same_topo && m_intersect2 &&
                                YAPSUtils::solveRayCollision( properties.initpos, dir, m_intersect2, colUVW, &colPrim ) )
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
                                YAPSUtils::solveRayCollision( properties.initpos, dir, m_intersect3, colUVW, &colPrim ) )
                        {
                            //cout << "\tCollision with start geo detected!!" << endl;
                            hasCollided = true;
                            // Get prim with same index but from final geo
                            colPrim = m_pgdp->getGEOPrimitive( 
                                    m_pgdp->primitiveOffset( colPrim->getMapIndex() ) );
                            colLift = 1e-1F;
                        }
                        else if( YAPSUtils::solveRayMinPoint( sample_pos,  m_bbox.sizeMax(),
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
                    //std::cout << "Perform collision detection directly on geo, no BBox available" << std::endl;
                    if( YAPSUtils::solveRayCollision( properties.initpos, dir, m_intersect, colUVW, &colPrim ) )
                    {
                        //std::cout << "Collision with end geo detected  geo for particle: " << properties.id << std::endl;
                        hasCollided = true;
                        colLift = 1e-1F;
                    }
                    else if( m_is_aux_same_topo )
                    {
                        //if( properties.id == 4 )
                        //std::cout << "Testing against initial geo for particle: " << properties.id << std::endl;
                        dir =  sample_pos - properties.initpos;
                        //cout << "Miss collision check!!!: " << properties.id << endl;
                        //cout << "Init pos: " << properties.initpos << ", End pos: " << sample_pos
                            //<< ", Col vector: " << dir << endl;
                        if( m_intersect2 && YAPSUtils::solveRayCollision( properties.initpos, dir, m_intersect2, colUVW, &colPrim ) )
                        {
                            //if( properties.id == 4 )
                            //std::cout << "\tCollision with start geo detected!!" << std::endl;
                            hasCollided = true;
                            // Get prim with same index but from final geo
                            colPrim = m_pgdp->getGEOPrimitive( 
                                    m_pgdp->primitiveOffset( colPrim->getMapIndex() ) );
                            colLift = 1e-1F;
                        }
                        else if( getAccurate() && isSecondayAuxiliaryGeoNeeded() && m_intersect3 && 
                                YAPSUtils::solveRayCollision( properties.initpos, dir, m_intersect3, colUVW, &colPrim ) )
                        {
                            //if( properties.id == 4 )
                            //std::cout << "\tCollision with aux2 geo detected!!" << std::endl;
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
                        if( !YAPSUtils::evaluateAttribAtPrim( colN, colPrim, colUVW, m_pgdp->findPointAttribute( "N" ) ) )
                        {
                            std::cout << "Error doing col normal interpolation" << std::endl;
                            return false;
                        }
                    }
                    else
                        colPrim->evaluateNormalVector( colN, colUVW.x(), colUVW.y() );
                    UT_Vector4 evalColP;
                    colPrim->evaluateInteriorPoint( evalColP, colUVW.x(), colUVW.y(), colUVW.z() );
                    colP = UT_Vector3(evalColP) ;
                    //cout << "Collision point for particle " << properties.id << ": " << colP << endl;
                    // Add small lift to ensure point is not inside the prim
                    colP += colN * ( colLift + m_col_offset );
                    fixP = true;
                    // Get collision velocity
                    if( m_has_v )
                    {
                        if( !YAPSUtils::evaluateAttribAtPrim( colV, colPrim, colUVW, m_pgdp->findPointAttribute( "v" ) ) )
                        {
                            std::cerr << "Error doing col vel interpolation" << std::endl;
                            std::cerr << "Attribute for velocity: " <<  m_v_hnd.getAttribute( )->getName() << std::endl;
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
                YAPSUtils::solveCollisionVel(properties, colN, m_col_bounciness, 
                        m_col_friction, m_seed, m_goalvel, m_col_roughness, &colV);
                //cout << "Vol val: " << vol_val << ", Gradient: " << colN << endl;
                //solveCollisionPos( properties.pos, colN, vol_val );
                if( fixP )
                    properties.pos = colP;
                properties.colP = colP;
                properties.colN = colN;
                properties.colUVW = colUVW;
                break;
            case STICK:
                // Update pos and vel, stop particle
                //properties.pos(1) = groundHeight;
                //solveCollisionPos( properties.pos, colN, vol_val );
                if( fixP )
                    properties.pos = colP;
                //properties.vel.assign(0, 0, 0);
                properties.vel = colV;
                properties.colP  = colP;
                properties.colN = colN;
                properties.colUVW = colUVW;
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
Field::solveForceField( ParticleProperties &properties )
{
    //std::cout << "Solve force field for particle: " << properties.id << std::endl;
    if( !isValid( ) )
        return false;
    if( m_type != Type::FORCE ) // Only allow fields that calculates forces
        return false;
    short inv = ( ( m_invert ) ? -1 : 1 ) * ( ( m_force_field_invert ) ? -1 : 1 );
    float vol_val = 0;
    UT_Vector3 force(0.0, 0.0, 0.0);
    UT_Vector3 sample_pos( properties.pos );
    bool       need_to_check_inside = false;
    // In fields that defines a closed surface this controls whether or not it
    // needs to be evaluated.
    bool       eval_field = false;
    float      mask = 1;

    //
    // Sample force field
    //
    switch( m_geo_type )
    {
        case GeoType::SDF :
            {
                // SDF force field
                // Quick check before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( m_mean_vol_prim )
                {
                    //std::cout << "\tSample SDF for force volumes" << std::endl;
                    if( !m_mean_vol_is_vdb )
                    {
                        // Houdini Volume
                        GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                        vol_val = vol->getValue( sample_pos ) * inv ;
                    }
                    else
                    {
                        // VDB volume
                        GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                        vol_val = vdb->getValueF( sample_pos ) * inv ;
                    }
                    if( getFieldApply() == 2 || ( !getFieldApply() && vol_val < 0 ) || ( getFieldApply() && vol_val >= 0 )   ) // Only update mask if is inside
                        eval_field = true;
                    else
                        return true; // Leave, field doesnt need to be evaluated
                    if( eval_field && getFieldScaleByDist() )
                        mask = SYSfit( SYSabs( vol_val ), 0, getFieldMaxDist(), 1, 0 );
                }
                else
                    eval_field = true;

                // Get force volumes
                if( eval_field && m_has_vector_vols && mask )
                {
                    if( !m_mean_vector_vol_is_vdb )
                    {
                        GEO_PrimVolume *vol0 = (GEO_PrimVolume *)m_mean_vector_vol_prims[0];
                        GEO_PrimVolume *vol1 = (GEO_PrimVolume *)m_mean_vector_vol_prims[1];
                        GEO_PrimVolume *vol2 = (GEO_PrimVolume *)m_mean_vector_vol_prims[2];
                        force.assign(vol0->getValue( sample_pos ),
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
                            force = vdb0->getValueV3( sample_pos );
                        }
                        else
                        {
                            force.assign(vdb0->getValueF( sample_pos ),
                                    vdb1->getValueF( sample_pos ),
                                    vdb2->getValueF(sample_pos ));
                        }
                    }
                }

                break;
            }
        case GeoType::FOG :
            {
                // FOG force field
                // Quick check before doing anything
                //std::cout << "\tSample force volumes" << std::endl;
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( m_mean_vol_prim )
                {
                    if( !m_mean_vol_is_vdb )
                    {
                        // Houdini Volume
                        GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                        vol_val = vol->getValue( sample_pos ) * inv ;
                    }
                    else
                    {
                        // VDB volume
                        GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                        vol_val = vdb->getValueF( sample_pos ) * inv ;
                    }
                    mask = vol_val;
                }

                // Get force volumes
                if( m_has_vector_vols && mask )
                {
                    if( !m_mean_vector_vol_is_vdb )
                    {
                        GEO_PrimVolume *vol0 = (GEO_PrimVolume *)m_mean_vector_vol_prims[0];
                        GEO_PrimVolume *vol1 = (GEO_PrimVolume *)m_mean_vector_vol_prims[1];
                        GEO_PrimVolume *vol2 = (GEO_PrimVolume *)m_mean_vector_vol_prims[2];
                        force.assign(vol0->getValue( sample_pos ),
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
                            force = vdb0->getValueV3( sample_pos );
                        }
                        else
                        {
                            force.assign(vdb0->getValueF( sample_pos ),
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
                    return true;

                float den = SYSclamp( m_mballs_expr->density( sample_pos ), 0.0, 1.0 );
                if( getFieldApply() == 2 || ( !getFieldApply() && den > 0 ) || ( getFieldApply() && den >= 0 )   ) // Only update mask if is inside
                    eval_field = true;
                else
                    return true; // Leave, field doesn't need to be evaluated
                if( m_invert)
                    den = 1 - den;
                mask = m_invert ? 1 - den : den;
                if( m_force_ref.isValid() && mask )
                {
                    //float mballs_force[3] = {0, 0, 0};
                    //m_mballs.computeAttribute( sample_pos, mballs_force, m_force_ref, 3 );
                    m_mballs.computeAttribute( sample_pos, force.data(), m_force_ref, 3 );
                    //force.assign( mballs_force[0], mballs_v[1], mballs_v[2] );
                }
                else
                    return true;

                break;
            }
        case GeoType::POLY :
            {
                // Polygons force field
                float dist = 0;
                UT_Vector3 colUVW( 0, 0, 0 );
                const GEO_Primitive *colPrim = 0;
                float colLift = 0;
                if( ( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) ) && !getFieldApply() )
                    return true;
                bool is_inside = YAPSUtils::solveRayIsInside( sample_pos, m_intersect );
                if( is_inside && getFieldApply() == 1 )
                    return true;
                else if( !is_inside && !getFieldApply() )
                    return true;
                if( m_force_ref.isValid() || getFieldScaleByDist() )
                {
                    YAPSUtils::solveRayMinPoint( sample_pos,  m_bbox.sizeMax() * 2, m_intersect, colUVW, dist, &colPrim) ;
                    if( getFieldScaleByDist() )
                        mask = SYSfit( dist, 0, getFieldMaxDist(), 1, 0 );
                    if( m_force_ref.isValid() && colPrim && mask )
                    {
                        if( !YAPSUtils::evaluateAttribAtPrim( force, colPrim, colUVW, m_force_ref.getAttribute() ) )
                            return false;
                    }
                }
                break;
            }
        case GeoType::PTC :
            {
                // Point cloud force field
                GA_Index idx = m_point_tree.findNearestIdx(sample_pos);
                if( idx < 0 )
                    return true;
                //std::cout << "Closest point: " << idx << std::endl;
                if( m_force_hnd.isValid() )
                    force = m_force_hnd.get( m_pgdp->pointOffset(idx) );
                else
                    return true;
                if( getFieldScaleByDist() )
                {
                    float dist = sample_pos.distance( m_pgdp->getPos3( m_pgdp->pointOffset(idx) ) );
                    mask = SYSfit( dist, 0, getFieldMaxDist(), 1, 0 );
                }
                break;


            }
    }

    //
    // Modify particle properties
    //
    properties.force += ( force + getFieldDirection() ) * mask * getFieldScale();
    //std::cout << "Force mask: " << mask << std::endl;
    //std::cout << "\tForce added to particle: " <<  ( force + getFieldDirection() ) * mask * getFieldScale() << std::endl;


    return true;
}

bool 
Field::solveAdvectField( ParticleProperties &properties )
{
    //std::cout << "Solve advect field for particle: " << properties.id << std::endl;
    if( !isValid( ) )
        return false;
    if( m_type != Type::ADVECT ) // Only allow fields that calculates velocities
        return false;
    short inv = ( ( m_invert ) ? -1 : 1 ) * ( ( m_force_field_invert ) ? -1 : 1 );
    float vol_val = 0;
    UT_Vector3 vel(0.0, 0.0, 0.0);
    UT_Vector3 sample_pos( properties.pos );
    bool       need_to_check_inside = false;
    // In fields that defines a closed surface this controls whether or not it
    // needs to be evaluated.
    bool       eval_field = false;
    float      mask = 1;

    //
    // Sample velocity field
    //
    switch( m_geo_type )
    {
        case GeoType::SDF :
            {
                // SDF velocity field
                // Quick check before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( m_mean_vol_prim )
                {
                    if( !m_mean_vol_is_vdb )
                    {
                        // Houdini Volume
                        GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                        vol_val = vol->getValue( sample_pos ) * inv ;
                    }
                    else
                    {
                        // VDB volume
                        GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                        vol_val = vdb->getValueF( sample_pos ) * inv ;
                    }
                    if( getFieldApply() == 2 || ( !getFieldApply() && vol_val < 0 ) || ( getFieldApply() && vol_val >= 0 )   ) // Only update mask if is inside
                        eval_field = true;
                    else
                        return true; // Leave, field doesn't need to be evaluated
                    if( eval_field && getFieldScaleByDist() )
                        mask = SYSfit( SYSabs( vol_val ), 0, getFieldMaxDist(), 1, 0 );
                }
                else
                    eval_field = true;

                // Get vel volumes
                if( eval_field && m_has_vector_vols && mask )
                {
                    if( !m_mean_vector_vol_is_vdb )
                    {
                        GEO_PrimVolume *vol0 = (GEO_PrimVolume *)m_mean_vector_vol_prims[0];
                        GEO_PrimVolume *vol1 = (GEO_PrimVolume *)m_mean_vector_vol_prims[1];
                        GEO_PrimVolume *vol2 = (GEO_PrimVolume *)m_mean_vector_vol_prims[2];
                        vel.assign(vol0->getValue( sample_pos ),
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
                            vel = vdb0->getValueV3( sample_pos );
                        }
                        else
                        {
                            vel.assign(vdb0->getValueF( sample_pos ),
                                    vdb1->getValueF( sample_pos ),
                                    vdb2->getValueF(sample_pos ));
                        }
                    }
                }

                break;
            }
        case GeoType::FOG :
            {
                // FOG vel field
                // Quick check before doing anything
                //std::cout << "\tSample vel volumes" << std::endl;
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( m_mean_vol_prim )
                {
                    if( !m_mean_vol_is_vdb )
                    {
                        // Houdini Volume
                        GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                        vol_val = vol->getValue( sample_pos ) * inv ;
                    }
                    else
                    {
                        // VDB volume
                        GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                        vol_val = vdb->getValueF( sample_pos ) * inv ;
                    }
                    mask = vol_val;
                }

                // Get vel volumes
                if( m_has_vector_vols && mask )
                {
                    if( !m_mean_vector_vol_is_vdb )
                    {
                        GEO_PrimVolume *vol0 = (GEO_PrimVolume *)m_mean_vector_vol_prims[0];
                        GEO_PrimVolume *vol1 = (GEO_PrimVolume *)m_mean_vector_vol_prims[1];
                        GEO_PrimVolume *vol2 = (GEO_PrimVolume *)m_mean_vector_vol_prims[2];
                        vel.assign(vol0->getValue( sample_pos ),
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
                            vel = vdb0->getValueV3( sample_pos );
                        }
                        else
                        {
                            vel.assign(vdb0->getValueF( sample_pos ),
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
                    return true;

                float den = SYSclamp( m_mballs_expr->density( sample_pos ), 0.0, 1.0 );
                if( getFieldApply() == 2 || ( !getFieldApply() && den > 0 ) || ( getFieldApply() && den >= 0 )   ) // Only update mask if is inside
                    eval_field = true;
                else
                    return true; // Leave, field doesn't need to be evaluated
                if( m_invert)
                    den = 1 - den;
                mask = m_invert ? 1 - den : den;
                if( m_v_ref.isValid() && mask )
                {
                    //float mballs_vel[3] = {0, 0, 0};
                    //m_mballs.computeAttribute( sample_pos, mballs_force, m_force_ref, 3 );
                    m_mballs.computeAttribute( sample_pos, vel.data(), m_v_ref, 3 );
                    //force.assign( mballs_force[0], mballs_v[1], mballs_v[2] );
                }
                else
                    return true;

                break;
            }
        case GeoType::POLY :
            {
                // Polygons advect field
                float dist = 0;
                UT_Vector3 colUVW( 0, 0, 0 );
                const GEO_Primitive *colPrim = 0;
                float colLift = 0;
                if( ( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) ) && !getFieldApply() )
                    return true;
                bool is_inside = YAPSUtils::solveRayIsInside( sample_pos, m_intersect );
                if( is_inside && getFieldApply() == 1 )
                    return true;
                else if( !is_inside && !getFieldApply() )
                    return true;
                if( m_v_ref.isValid() || getFieldScaleByDist() )
                {
                    YAPSUtils::solveRayMinPoint( sample_pos,  m_bbox.sizeMax() * 2, m_intersect, colUVW, dist, &colPrim) ;
                    if( getFieldScaleByDist() )
                        mask = SYSfit( dist, 0, getFieldMaxDist(), 1, 0 );
                    if( m_v_ref.isValid() && colPrim && mask )
                    {
                        if( !YAPSUtils::evaluateAttribAtPrim( vel, colPrim, colUVW, m_v_ref.getAttribute() ) )
                            return false;
                    }
                }
                break;
            }
        case GeoType::PTC :
            {
                // Point cloud force field
                GA_Index idx = m_point_tree.findNearestIdx(sample_pos);
                if( idx < 0 )
                    return true;
                if( m_v_hnd.isValid() )
                    vel = m_v_hnd.get( m_pgdp->pointOffset(idx) );
                else
                    return true;
                if( getFieldScaleByDist() )
                {
                    float dist = sample_pos.distance( m_pgdp->getPos3( m_pgdp->pointOffset(idx) ) );
                    mask = SYSfit( dist, 0, getFieldMaxDist(), 1, 0 );
                }
                break;
            }
    }

    //
    // Modify particle properties
    //
    properties.vel += ( vel + getFieldDirection() ) * mask * getFieldScale();
    //std::cout << "Vel mask: " << mask << std::endl;
    //std::cout << "\tVel added to particle: " <<  ( vel + getFieldDirection() ) * mask * getFieldScale() << std::endl;


    return true;
}

bool 
Field::solveDragField( ParticleProperties &properties )
{
    //std::cout << "Solve drag field for particle: " << properties.id << std::endl;
    if( !isValid( ) )
        return false;
    if( m_type != Type::DRAG ) // Only allow fields that calculates drag
        return false;
    short inv = ( ( m_invert ) ? -1 : 1 ) * ( ( m_force_field_invert ) ? -1 : 1 );
    float vol_val = 0;
    float drag = 0;
    UT_Vector3 sample_pos( properties.pos );
    bool       drag_from_field = false; // Whether or not drag value is sampled from field, or field just provide a mask
    // In fields that defines a closed surface this controls whether or not it
    // needs to be evaluated.
    bool       eval_field = false;
    float      mask = 1;

    //
    // Sample velocity field
    //
    switch( m_geo_type )
    {
        case GeoType::SDF :
            {
                // SDF velocity field
                // Quick check before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( !m_mean_vol_prim )
                    return false;
                if( !m_mean_vol_is_vdb )
                {
                    // Houdini Volume
                    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                    vol_val = vol->getValue( sample_pos ) * inv ;
                }
                else
                {
                    // VDB volume
                    GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                    vol_val = vdb->getValueF( sample_pos ) * inv ;
                }
                if( getFieldApply() == 2 || ( !getFieldApply() && vol_val < 0 ) || ( getFieldApply() && vol_val >= 0 )   ) // Only update mask if is inside
                    eval_field = true;
                else
                    return true; // Leave, field doesn't need to be evaluated
                if( eval_field && getFieldScaleByDist() )
                    mask = SYSfit( SYSabs( vol_val ), 0, getFieldMaxDist(), 1, 0 );

                drag = getFieldScale();

                break;
            }
        case GeoType::FOG :
            {
                // FOG vel field
                // Quick check before doing anything
                //std::cout << "\tSample vel volumes" << std::endl;
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( !m_mean_vol_prim )
                    return false;
                if( !m_mean_vol_is_vdb )
                {
                    // Houdini Volume
                    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                    vol_val = vol->getValue( sample_pos ) * inv ;
                }
                else
                {
                    // VDB volume
                    GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                    vol_val = vdb->getValueF( sample_pos ) * inv ;
                }
                drag = vol_val * getFieldScale();

                break;
            }
        case GeoType::META :
            {
                // Quick before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                float den = SYSclamp( m_mballs_expr->density( sample_pos ), 0.0, 1.0 );
                if( getFieldApply() == 2 || ( !getFieldApply() && den > 0 ) || ( getFieldApply() && den >= 0 )   ) // Only update mask if is inside
                    eval_field = true;
                else
                    return true; // Leave, field doesn't need to be evaluated
                if( m_invert)
                    den = 1 - den;
                mask = m_invert ? 1 - den : den;
                if( m_drag_ref.isValid() && mask )
                {
                    //float mballs_vel[3] = {0, 0, 0};
                    //m_mballs.computeAttribute( sample_pos, mballs_force, m_force_ref, 3 );
                    m_mballs.computeAttribute( sample_pos, &drag, m_drag_ref, 1 );
                    //force.assign( mballs_force[0], mballs_v[1], mballs_v[2] );
                }
                drag = m_drag_ref.isValid() ? drag * getFieldScale() : getFieldScale();

                break;
            }
        case GeoType::POLY :
            {
                // Polygons advect field
                float dist = 0;
                UT_Vector3 colUVW( 0, 0, 0 );
                const GEO_Primitive *colPrim = 0;
                float colLift = 0;
                if( ( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) ) && !getFieldApply() )
                    return true;
                bool is_inside = YAPSUtils::solveRayIsInside( sample_pos, m_intersect );
                if( is_inside && getFieldApply() == 1 )
                    return true;
                else if( !is_inside && !getFieldApply() )
                    return true;
                if( m_drag_ref.isValid() || getFieldScaleByDist() )
                {
                    YAPSUtils::solveRayMinPoint( sample_pos,  m_bbox.sizeMax() * 2, m_intersect, colUVW, dist, &colPrim) ;
                    if( getFieldScaleByDist() )
                        mask = SYSfit( dist, 0, getFieldMaxDist(), 1, 0 );
                    if( m_drag_ref.isValid() && colPrim && mask )
                    {
                        if( !YAPSUtils::evaluateAttribAtPrimF( drag, colPrim, colUVW, m_drag_ref.getAttribute() ) )
                            return false;
                    }
                }
                drag = m_drag_ref.isValid() ? drag * getFieldScale() : getFieldScale();
                break;
            }
        case GeoType::PTC :
            {
                // Point cloud force field
                GA_Index idx = m_point_tree.findNearestIdx(sample_pos);
                if( idx < 0 )
                    return true;
                if( m_drag_hnd.isValid() )
                    drag = m_drag_hnd.get( m_pgdp->pointOffset(idx) ) * getFieldScale();
                else
                    return true;
                if( getFieldScaleByDist() )
                {
                    float dist = sample_pos.distance( m_pgdp->getPos3( m_pgdp->pointOffset(idx) ) );
                    mask = SYSfit( dist, 0, getFieldMaxDist(), 1, 0 );
                }
                break;
            }
    }

    //
    // Modify particle properties
    //
    properties.drag += drag * mask;
    //std::cout << "Drag mask: " << mask << std::endl;
    //std::cout << "\tDrag added to particle: " <<  drag * mask << std::endl;

    return true;
}

bool 
Field::solveKillField( ParticleProperties &properties )
{
    //std::cout << "Solve kill field for particle: " << properties.id << std::endl;
    if( !isValid( ) )
        return false;
    if( m_type != Type::KILL ) // Only allow fields that calculates kill
        return false;
    short inv = ( ( m_invert ) ? -1 : 1 ) * ( ( m_force_field_invert ) ? -1 : 1 );
    float vol_val = 0;
    float kill = 0;
    UT_Vector3 sample_pos( properties.pos );
    bool       drag_from_field = false; // Whether or not drag value is sampled from field, or field just provide a mask
    // In fields that defines a closed surface this controls whether or not it
    // needs to be evaluated.
    bool       eval_field = false;
    float      mask = 1;

    //
    // Sample velocity field
    //
    switch( m_geo_type )
    {
        case GeoType::SDF :
            {
                // SDF kill field
                // Quick check before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( !m_mean_vol_prim )
                    return false;
                if( !m_mean_vol_is_vdb )
                {
                    // Houdini Volume
                    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                    vol_val = vol->getValue( sample_pos ) * inv ;
                }
                else
                {
                    // VDB volume
                    GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                    vol_val = vdb->getValueF( sample_pos ) * inv ;
                }
                if( getFieldApply() == 2 || ( !getFieldApply() && vol_val < 0 ) || ( getFieldApply() && vol_val >= 0 )   ) // Only update mask if is inside
                    eval_field = true;
                else
                    return true; // Leave, field doesn't need to be evaluated
                if( eval_field && getFieldScaleByDist() )
                    mask = SYSfit( SYSabs( vol_val ), 0, getFieldMaxDist(), 1, 0 );

                kill = getFieldScale();

                break;
            }
        case GeoType::FOG :
            {
                // FOG kill field
                // Quick check before doing anything
                //std::cout << "\tSample kill volume" << std::endl;
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( !m_mean_vol_prim )
                    return false;
                if( !m_mean_vol_is_vdb )
                {
                    // Houdini Volume
                    GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                    vol_val = vol->getValue( sample_pos ) * inv ;
                }
                else
                {
                    // VDB volume
                    GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                    vol_val = vdb->getValueF( sample_pos ) * inv ;
                }
                kill = vol_val * getFieldScale();

                break;
            }
        case GeoType::META :
            {
                // Quick before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                float den = SYSclamp( m_mballs_expr->density( sample_pos ), 0.0, 1.0 );
                if( getFieldApply() == 2 || ( !getFieldApply() && den > 0 ) || ( getFieldApply() && den >= 0 )   ) // Only update mask if is inside
                    eval_field = true;
                else
                    return true; // Leave, field doesn't need to be evaluated
                if( m_invert)
                    den = 1 - den;
                mask = m_invert ? 1 - den : den;
                if( m_kill_ref.isValid() && mask )
                {
                    //float mballs_vel[3] = {0, 0, 0};
                    //m_mballs.computeAttribute( sample_pos, mballs_force, m_force_ref, 3 );
                    m_mballs.computeAttribute( sample_pos, &kill, m_kill_ref, 1 );
                    //force.assign( mballs_force[0], mballs_v[1], mballs_v[2] );
                }
                kill = m_kill_ref.isValid() ? kill * getFieldScale() : getFieldScale();

                break;
            }
        case GeoType::POLY :
            {
                // Polygons kill field
                float dist = 0;
                UT_Vector3 colUVW( 0, 0, 0 );
                const GEO_Primitive *colPrim = 0;
                float colLift = 0;
                if( ( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) ) && !getFieldApply() )
                    return true;
                bool is_inside = YAPSUtils::solveRayIsInside( sample_pos, m_intersect );
                if( is_inside && getFieldApply() == 1 )
                    return true;
                else if( !is_inside && !getFieldApply() )
                    return true;
                if( m_kill_ref.isValid() || getFieldScaleByDist() )
                {
                    YAPSUtils::solveRayMinPoint( sample_pos,  m_bbox.sizeMax() * 2, m_intersect, colUVW, dist, &colPrim) ;
                    if( getFieldScaleByDist() )
                        mask = SYSfit( dist, 0, getFieldMaxDist(), 1, 0 );
                    if( m_kill_ref.isValid() && colPrim && mask )
                    {
                        if( !YAPSUtils::evaluateAttribAtPrimF( kill, colPrim, colUVW, m_kill_ref.getAttribute() ) )
                            return false;
                    }
                }
                kill = m_kill_ref.isValid() ? kill * getFieldScale() : getFieldScale();
                break;
            }
        case GeoType::PTC :
            {
                // Point cloud kill field
                GA_Index idx = m_point_tree.findNearestIdx(sample_pos);
                if( idx < 0 )
                    return true;
                if( m_kill_hnd.isValid() )
                    kill = m_kill_hnd.get( m_pgdp->pointOffset(idx) ) * getFieldScale();
                else
                    return true;
                if( getFieldScaleByDist() )
                {
                    float dist = sample_pos.distance( m_pgdp->getPos3( m_pgdp->pointOffset(idx) ) );
                    mask = SYSfit( dist, 0, getFieldMaxDist(), 1, 0 );
                }
                break;
            }
    }

    //
    // Modify particle properties
    //
    kill = SYSabs( kill );
    if( !SYSequalZero( kill ) && kill < 0.99 )
    {
        // Apply kill as probability to mask particle as death
        fpreal32 rnd = SYSfastRandom( m_seed );
        //std::cout << "\tRandom: " <<  rnd << std::endl;
        if( rnd < kill )
        {
            properties.state |= DEATH;
            properties.state &= ~MOVING;
        }
    }
    else if( kill >= 0.99 )
    {
        properties.state |= DEATH;
        properties.state &= ~MOVING;

    }
    //properties.drag += drag * mask;
    //std::cout << "\tKill probability: " <<  kill << std::endl;

    return true;
}

bool 
Field::solveDensityField( ParticleProperties &properties )
{
    //std::cout << "Solve density field for particle: " << properties.id << std::endl;
    if( !isValid( ) )
        return false;
    if( m_type != Type::DENSITY ) // Only allow fields that calculates density gradients
        return false;
    short inv = ( ( m_invert ) ? -1 : 1 ) * ( ( m_force_field_invert ) ? -1 : 1 );
    float vol_val = 0;
    UT_Vector3 grad(0.0, 0.0, 0.0);
    UT_Vector3 sample_pos( properties.pos );
    float      mask = 1;

    //
    // Sample velocity field
    //
    switch( m_geo_type )
    {
        case GeoType::SDF :
            {
                // SDF velocity field
                // Quick check before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( m_mean_vol_prim )
                {
                    if( !m_mean_vol_is_vdb )
                    {
                        // Houdini Volume
                        GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                        grad = vol->getGradient( sample_pos ) * inv ;
                        vol_val = vol->getValue( sample_pos ) * inv ;
                    }
                    else
                    {
                        // VDB volume
                        GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                        grad = vdb->getGradient( sample_pos ) * inv ;
                        vol_val = vdb->getValueF( sample_pos ) * inv ;
                    }
                    if( getFieldApply() == 2 || ( !getFieldApply() && vol_val < 0 ) || ( getFieldApply() && vol_val >= 0 )   ) // Only update mask if is inside
                    {

                    }
                    else
                        return true; // Leave, field doesn't need to be evaluated
                    if( getFieldScaleByDist() )
                        mask = SYSfit( SYSabs( vol_val ), 0, getFieldMaxDist(), 1, 0 );
                    // Invert grad for SDF volumes:
                    grad *= -1;
                }

                break;
            }
        case GeoType::FOG :
            {
                // FOG vel field
                // Quick check before doing anything
                //std::cout << "\tSample vel volumes" << std::endl;
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                if( m_mean_vol_prim )
                {
                    if( !m_mean_vol_is_vdb )
                    {
                        // Houdini Volume
                        GEO_PrimVolume *vol = (GEO_PrimVolume *)m_mean_vol_prim;
                        grad = vol->getGradient( sample_pos ) * inv ;
                        //vol_val = vol->getValue( sample_pos ) * inv ;
                    }
                    else
                    {
                        // VDB volume
                        GEO_PrimVDB *vdb = (GEO_PrimVDB *)m_mean_vol_prim;
                        grad = vdb->getGradient( sample_pos ) * inv ;
                        //vol_val = vdb->getValueF( sample_pos ) * inv ;
                    }
                    //mask = vol_val;
                }

                break;
            }
        case GeoType::META :
            {
                // Quick before doing anything
                if( m_bbox.isValid() && !m_bbox.isInside( properties.pos ) )
                    return true;

                float sample = m_mballs_expr->grad( sample_pos, grad );
                if( m_invert)
                    grad *= -1;

                break;
            }
    }

    //
    // Modify particle properties
    //
    if( !m_field_advect_type )
        properties.force += ( grad + getFieldDirection() ) * mask * getFieldScale();
    else
        properties.vel += ( grad + getFieldDirection() ) * mask * getFieldScale();
    //std::cout << "Vel mask: " << mask << std::endl;
    //std::cout << "\tAdvect added to particle: " <<  ( grad + getFieldDirection() ) * mask * getFieldScale() << std::endl;


    return true;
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
                            return getAccurate();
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
    //std::cout << "Time depend: " << m_isTimeDep << ", sample: " << sample << ", Substeps: " << m_substeps << std::endl;
    if( !m_isTimeDep && !force )
        return true;
    if ( !m_accurate && (sample+1) < m_substeps && !force )
        return true;

    //std::cout << "Release field" << std::endl;
    // TODO: this function needs to be smarter, I'm releasing all the data when
    // actually the next frames data is needed for the next frame so I can just
    // make the m_pgdp point to the next frame, and only release past data

    if( !isAuxiliaryGeoNeeded() )
    {
        if( m_pgdp_hnd.isValid( ) )
        {
            //std::cout << "\t\t\tCollision geo released" << std::endl;
            if( m_pgdp_hnd.getPreserveRequest() )
                m_pgdp_hnd.removePreserveRequest();
            //m_pgdp_hnd.unlock( m_pgdp );
            m_pgdp_hnd = GU_ConstDetailHandle();
            //m_pgdp_hnd.deleteGdp();
            m_pgdp = 0;
            if( m_intersect )
                m_intersect->clear();
                //m_intersect->init();
            m_point_tree.clear();
        }
    }
    if( !isSecondayAuxiliaryGeoNeeded() )
    {
        if( m_pgdp_aux1_hnd.isValid( ) )
        {
            //std::cout << "\t\t\tAux collision geo released" << std::endl;
            if( m_pgdp_aux1_hnd.getPreserveRequest() )
                m_pgdp_aux1_hnd.removePreserveRequest();
            //m_pgdp_aux1_hnd.unlock( m_pgdp_aux1 );
            m_pgdp_aux1_hnd = GU_ConstDetailHandle();
            //m_pgdp_aux1_hnd.deleteGdp();
            m_pgdp_aux1 = 0;
            if( m_intersect2 )
                m_intersect2->clear();
                //m_intersect2->init();
        }
    }
    if( m_pgdp_aux2_hnd.isValid( ) )
    {
        //std::cout << "\t\t\tAux 2 Collision geo released" << std::endl;
        if( m_pgdp_aux2_hnd.getPreserveRequest() )
            m_pgdp_aux2_hnd.removePreserveRequest();
        //m_pgdp_aux2_hnd.unlock( m_pgdp_aux2 );
        m_pgdp_aux2_hnd = GU_ConstDetailHandle();
        //m_pgdp_aux2_hnd.deleteGdp();
        m_pgdp_aux2 = 0;
        if( m_intersect3 )
            m_intersect3->clear();
            //m_intersect3->init();
    }

    return true;

}

