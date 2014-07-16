#include <UT/UT_DSOVersion.h>

#include <UT/UT_Interrupt.h>
#include <UT/UT_Vector3.h>
#include <UT/UT_Vector4.h>

#include <GEO/GEO_PrimPart.h>

#include <GU/GU_Detail.h>
#include <GU/GU_RayIntersect.h>

#include <PRM/PRM_Include.h>

#include <OP/OP_Director.h>
#include <OP/OP_Operator.h>
#include <OP/OP_OperatorTable.h>

#include "SOP_Phenomenon.h"

#define __DEBUG__ 1

// Register new operator
    void
newSopOperator(OP_OperatorTable *table)
{
    table->addOperator(new OP_Operator("pgp_phenomenon",
                "Phenomenon",
                SOP_Phenomenon::myConstructor,
                SOP_Phenomenon::myTemplateList,
                1,	// Min required sources
                2,	// Maximum sources
                0));
}

// Number of paramters:
const int   SOP_Phenomenon::NUMPARM = 15;

// Parameters names
PRM_Name 
SOP_Phenomenon::names[] = {
};

PRM_Name SOP_Phenomenon::simSwitcherName = "sim_switcher";

PRM_Name 
SOP_Phenomenon::emisionNames[] = {
    PRM_Name("start",	    "Start Frame"),
    PRM_Name("substeps",    "Substeps"),
    PRM_Name("seed",	    "Seed"),
    PRM_Name("randomEmit",  "Random Emission"),
    PRM_Name("birthType",   "Birth Type"),
    PRM_Name("birth",	    "Birth Rate"),
    PRM_Name("justBornGrp", "Create Just Born Group"),
    PRM_Name("life",        "Life Expectancy"),
    PRM_Name("lifevar",     "Life Variance"),
    PRM_Name("maxparticles","Max # of Particles"),
    PRM_Name("inheritvel",  "Inherit Velocity"),
    PRM_Name("vel",         "Add Velocity"),
    PRM_Name("var",         "Variance"),
};

PRM_Name 
SOP_Phenomenon::simNames[] = {
    PRM_Name("force",	    "Force"),
};

PRM_Name 
SOP_Phenomenon::noiseNames[] = {
};

PRM_Name 
SOP_Phenomenon::fluidNames[] = {
};

PRM_Name 
SOP_Phenomenon::ptcNames[] = {
};

PRM_Name 
SOP_Phenomenon::attributesNames[] = {
};

// Parameters defaults
PRM_Default 
SOP_Phenomenon::defaults[] = {
};

PRM_Default 
SOP_Phenomenon::simSwitcherDefaults[] = {
    PRM_Default(13, "Emision"), 
    PRM_Default(1, "Sim"), 
    PRM_Default(0, "Noise"), 
    PRM_Default(0, "Fluid"), 
    PRM_Default(0, "Point Cloud"), 
    PRM_Default(0, "Attributes"), 
};

PRM_Default 
SOP_Phenomenon::emisionDefaults[] = {
    PRM_Default(1, "$FSTART"),
    PRM_Default(1, ""),
    PRM_Default(0, ""),
    PRM_Default(0, ""),
    PRM_Default(1, ""),
    PRM_Default(10, ""),
    PRM_Default(0, ""),
    PRM_Default(10, ""),
    PRM_Default(0, ""),
    PRM_Default(0, ""),
    PRM_Default(1, ""),
    PRM_Default(0, ""), PRM_Default(0, ""), PRM_Default(0, ""),
    PRM_Default(0, ""), PRM_Default(0, ""), PRM_Default(0, ""),
};

PRM_Default 
SOP_Phenomenon::simDefaults[] = {
    PRM_Default(0, ""), PRM_Default(0, ""), PRM_Default(0, ""),
};

PRM_Default 
SOP_Phenomenon::noiseDefaults[] = {
};

PRM_Default 
SOP_Phenomenon::fluidDefaults[] = {
};

PRM_Default 
SOP_Phenomenon::ptcDefaults[] = {
};

PRM_Default 
SOP_Phenomenon::attributesDefaults[] = {
};

// Ranges
PRM_Range
SOP_Phenomenon::substeps_range = PRM_Range(PRM_RANGE_RESTRICTED, 1, PRM_RANGE_UI, 5);
PRM_Range
SOP_Phenomenon::life_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 10);
PRM_Range
SOP_Phenomenon::lifevar_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 1);
PRM_Range
SOP_Phenomenon::maxparticles_range = PRM_Range(PRM_RANGE_RESTRICTED, 0, PRM_RANGE_UI, 100000);

// Menus
PRM_Item
SOP_Phenomenon::birthType_menu_items[] = {
    PRM_Item("0",   "Birth per second"),
    PRM_Item("1",   "Birth per frame"),
    PRM_Item(0),
};
    PRM_ChoiceList
SOP_Phenomenon::birthType_menu = PRM_ChoiceList((PRM_ChoiceListType)
        (PRM_CHOICELIST_EXCLUSIVE | PRM_CHOICELIST_REPLACE), birthType_menu_items);



    // Parameters help
    const char  *SOP_Phenomenon::start_help = "Set simulation start frame. Sim will be rest at this frame";
    const char  *SOP_Phenomenon::seed_help = "Set seed for simulation. Change it to get varations for the same sim";
    const char  *SOP_Phenomenon::substeps_help = "Simulation steps per frame. More than 1 will perform oversampling, more samples per frame";
    const char  *SOP_Phenomenon::randomEmit_help = "Enable random point emission";
    const char  *SOP_Phenomenon::birthType_help = "How birth rate is used: per second, or per frame";
    const char  *SOP_Phenomenon::birth_help = "Birth rate. Number of particles to create per simulation step";
    const char  *SOP_Phenomenon::justBornGrp_help = "Create a group called justBorn for just created particles";
    const char  *SOP_Phenomenon::life_help = "How long thw particle will live (in seconds)";
    const char  *SOP_Phenomenon::lifevar_help = "Particles will live the number of seconds in Life expectancy, plus or minus this number of seconds. Use 0 for no variance.";
    const char  *SOP_Phenomenon::maxparticles_help = "Controls the maximum number of particles that can exist in the simulation at any given moment. A value of 0 means particles can always be birthed.";
    const char  *SOP_Phenomenon::inheritvel_help = "Scale amount of velocity to inherit from source point";
    const char  *SOP_Phenomenon::vel_help = "Add to inherit velocity.";
    const char  *SOP_Phenomenon::var_help = "Add variance to inherit velocity. The node will add +/- from 0 to this number along each axis";

    const char  *SOP_Phenomenon::force_help = "Simulation global force";


    // Parameters disable lists

    // Define parameters
    PRM_Template
    SOP_Phenomenon::myTemplateList[] = {
        PRM_Template(PRM_STRING,    1, &PRMgroupName, 0, &SOP_Node::pointGroupMenu),
        // Tabs
        PRM_Template(PRM_SWITCHER,	sizeof(simSwitcherDefaults) / sizeof(PRM_Default), &simSwitcherName, 
                simSwitcherDefaults),
        // Emision paramters
        PRM_Template(PRM_INT,	1, &emisionNames[0], &emisionDefaults[0], NULL, NULL, 0, NULL, 1, start_help, NULL), // Start Frame
        PRM_Template(PRM_INT,	1, &emisionNames[1], &emisionDefaults[1], NULL, &substeps_range, 0, NULL, 1, substeps_help, NULL), // Substeps
        PRM_Template(PRM_INT,	1, &emisionNames[2], &emisionDefaults[2], NULL, NULL, 0, NULL, 1, seed_help, NULL), // Seed
        PRM_Template(PRM_TOGGLE,	1, &emisionNames[3], &emisionDefaults[3], NULL, NULL, 0, NULL, 1, randomEmit_help, NULL), // Random Emission
        PRM_Template(PRM_INT,	1, &emisionNames[4], &emisionDefaults[4], &birthType_menu, NULL, 0, NULL, 1, birthType_help, NULL), // Birth Type
        PRM_Template(PRM_INT,	1, &emisionNames[5], &emisionDefaults[5], NULL, NULL, 0, NULL, 1, birth_help, NULL), // Birth Rate
        PRM_Template(PRM_TOGGLE,	1, &emisionNames[6], &emisionDefaults[6], NULL, NULL, 0, NULL, 1, justBornGrp_help, NULL), // Create Just Born Group
        PRM_Template(PRM_FLT,	1, &emisionNames[7], &emisionDefaults[7], NULL, &life_range, 0, NULL, 1, life_help, NULL), // Life
        PRM_Template(PRM_FLT,	1, &emisionNames[8], &emisionDefaults[8], NULL, &lifevar_range, 0, NULL, 1, lifevar_help, NULL), // Life variance
        PRM_Template(PRM_INT,	1, &emisionNames[9], &emisionDefaults[9], NULL, &maxparticles_range, 0, NULL, 1, maxparticles_help, NULL), // Max # of particles
        PRM_Template(PRM_FLT,	1, &emisionNames[10], &emisionDefaults[10], NULL, NULL, 0, NULL, 1, inheritvel_help, NULL), // Inherit Velocity
        PRM_Template(PRM_XYZ,	3, &emisionNames[11], &emisionDefaults[11], NULL, NULL, 0, NULL, 1, vel_help, NULL), // Add Velocity
        PRM_Template(PRM_XYZ,	3, &emisionNames[12], &emisionDefaults[14], NULL, NULL, 0, NULL, 1, var_help, NULL), // Variance
        // Sim parameters
        PRM_Template(PRM_XYZ,	3, &simNames[0], &simDefaults[0], NULL, NULL, 0, NULL, 1, force_help, NULL), // Force
        // Noise parameters
        // Fluid parameters
        // Point Cloud parameters
        // Attributes paramters
        PRM_Template(),
    };

int *
SOP_Phenomenon::myOffsets = 0;

// Just born group name:
const char  *SOP_Phenomenon::justBornGrpName = "justBorn";


OP_Node *
SOP_Phenomenon::myConstructor(OP_Network *net, const char *name, OP_Operator *op)
{
    return new SOP_Phenomenon(net, name, op);
}

SOP_Phenomenon::SOP_Phenomenon(OP_Network *net, const char *name, OP_Operator *op)
: SOP_Node(net, name, op)
{
    // Make sure that our offsets are allocated.  Here we allow up to 32
    // parameters, no harm in over allocating.  The definition for this
    // function is in OP/OP_Parameters.h
    if (!myOffsets)
        myOffsets = allocIndirect(32);

    // Now, flag that nothing has been built yet...
    m_v_h.clear();
    m_id_h.clear();
    m_age_h.clear();
    m_life_h.clear();
    m_sourcev_h.clear();

    // Init some variables:
    justBornGrp = NULL;
    sourceGrp = NULL;
    m_pSourceGdp = NULL;
    m_pCollider = NULL;
    m_pParticleSystem = NULL;
}

SOP_Phenomenon::~SOP_Phenomenon() {}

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

    sourceGrp = 0;

    // If the group string is not null, then we try to parse the group.
    if (m_sourceGrpName_prm.isstring())
    {
        sourceGrp = parsePointGroups((const char *)m_sourceGrpName_prm, pgdp);

        // If the group is not valid, then the group string is invalid
        // as well.  Thus, we add an error to this SOP.
        if (!sourceGrp)
        {
            addError(SOP_ERR_BADGROUP, m_sourceGrpName_prm);
        }
        else if (!alone)
        {
            // If the parsed group is valid, then we want to highlight
            // only the group.  The second argument of "1" means that
            // we want the selection to have the same type as our group.
            select(*(GA_Group *)sourceGrp, 1);
        }
    }
    else if (!alone)
    {
        // If no group string is specified, then we operate on the entire
        // geometry, so we highlight every point for this SOP.
        select(GU_SPoint);
    }

    // This is where we notify our handles (if any) if the inputs have changed.
    checkInputChanged(0, -1, myDetailGroupPair, pgdp, sourceGrp);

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

#ifdef __DEBUG__
    cout << "Birth particle ..." << endl;
#endif
    // Check current number od particles is less than maximum, otherwise leave this function
    if ((m_pParticleSystem->getNumParticles() < m_maxparticles_prm) || (m_maxparticles_prm == 0))
    {

        // Birth particle and select source point
        // Strictly speaking, we should be using mySource->getPointMap() for the
        // initial invalid point, but mySource may be NULL.
        cout << "DEBUG" << endl;
        GA_Offset srcptoff = GA_INVALID_OFFSET;
        GA_Offset vtxoff = m_pParticleSystem->giveBirth();
        if (m_pSourceGdp)
        {
            // TODO: Usar sourceGrp
            if (m_sourceNum >= m_pSourceGdp->getPointMap().indexSize())
                m_sourceNum = 0;
            if (m_pSourceGdp->getPointMap().indexSize() > 0) // No points in the input
                srcptoff = m_pSourceGdp->pointOffset(m_sourceNum);
            m_sourceNum++; // Move on to the next source point...
        }
        // Init particle
        cout << "DEBUG" << endl;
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

        cout << "DEBUG" << endl;
        // Init attributes:
        // id
        m_id_h.set(ptoff, m_particleIndexIt++);
        // Velocity
        m_v_h.set(ptoff, particlev);
        // Age
        m_age_h.set(ptoff, 0.0);
        // Life
        m_life_h.set(ptoff, SYSmax(m_life_prm + (SYSfastRandomZero(m_seed) * 2 * m_lifevar_prm), 0.0));
        // Put particle in justBorn group if needed
        if (m_justBornGrp_prm)
            justBornGrp->addOffset(ptoff);
    }
}

int
SOP_Phenomenon::moveParticle(GA_Offset ptoff, const UT_Vector3 &force, double sampleTime)
{
    fpreal32 age = m_age_h.get(ptoff);
    fpreal32 life = m_life_h.get(ptoff);
    age += m_tinc;
    m_age_h.set(ptoff, age); // Store back in point
    if (age >= life)
        return 0;               // The particle should die!

    float tinc = 1./30.;        // Hardwire 1/30 of a second time inc...

    // Adjust the velocity (based on the force) - of course, the multiplies
    // can be pulled out of the loop...
    UT_Vector3 vel = m_v_h.get(ptoff);
    vel += m_tinc * force;
    m_v_h.set(ptoff, vel);


    //
    // Evaluate collisions
    //
    if (m_pCollider)
    {
        UT_Vector3 dir = vel * tinc;

        // here, we only allow hits within the length of the velocity vector
        GU_RayInfo info(dir.normalize());

        UT_Vector3 start = gdp->getPos3(ptoff);
        if (m_pCollider->sendRay(start, dir, info) > 0)
            return 0;	// We hit something, so kill the particle
    }

    //
    // Update position
    //
    UT_Vector3 pos = gdp->getPos3(ptoff);
    pos += tinc * vel;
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
    UT_Vector3		force;

    // Get number of particle to birth in this sample
    /*nbirth = prm_birthType ? (prm_birth / (chman->getSamplesPerSec())) : prm_birth;*/
    nbirthFloat = prm_birthType ? prm_birth : ((float)prm_birth / (float)(chman->getSamplesPerSec())) ;
    /*carryOnParticle = floor(nbirthFloat * 100000.0f) / 100000.0f;*/
    if (!prm_birthType) // Emission per second
    {
        carryOnParticle += modf(nbirthFloat, &nbirth);
        if (carryOnParticle >= 1)
        {
            nbirth ++;
            carryOnParticle = 0;
        }
    }
    else // Emission per frame
    {
        nbirth = (double)nbirthFloat;
    }

    cout << "Particles to create: " << nbirth << endl;
    cout << "Carry on  particles: " << carryOnParticle << endl;

    if (error() >= UT_ERROR_ABORT)
        return;

    //
    // Birth particles
    //
    for (i = 0; i < nbirth; i++)
        birthParticle(sampleTime);

    //
    // Advect particles
    //
    for (GA_Index i = 0; i < m_pParticleSystem->getNumParticles(); i++)
    {
        // TODO: Compute forces to apply to current particle
        // Assign simple force
        force.assign(FX(now), FY(now), FZ(now));
        if (!moveParticle(m_pParticleSystem->vertexPoint(i), force, sampleTime))
            m_pParticleSystem->deadParticle(i);
    }

    //
    // Remove death particles
    //
    m_pParticleSystem->deleteDead();
}

/** 
 * Init particle system
 * Reset GDP and all local data related to the particle system itself.
 */
    void
SOP_Phenomenon::initSystem()
{
#ifdef __DEBUG__
    cout << "Init particle system ..." << endl;
#endif
    UT_String	 grp_name;

    // Init particle system GDP
    if (!gdp) gdp = new GU_Detail;

    // Check to see if we really need to reset everything
    if (gdp->getPointMap().indexSize() > 0 || m_v_h.isInvalid())
    {
        // Init GDP
        m_sourceNum = 0;
        gdp->clearAndDestroy();
        m_pParticleSystem = (GEO_PrimParticle *)gdp->appendPrimitive(GEO_PRIMPART);
        m_pParticleSystem->clearAndDestroy();

        // Init internal data:
        m_seed = (uint)SEED();
        m_particleIndexIt = 0;

        // Particles attributes
        // A vector attribute will be transformed correctly by following
        //	SOPs.  Use float types for stuff like color...
        m_v_h = GA_RWHandleV3(gdp->addFloatTuple(GA_ATTRIB_POINT, "v", 3));
        if (m_v_h.isValid())
            m_v_h.getAttribute()->setTypeInfo(GA_TYPE_VECTOR);
        m_life_h = GA_RWHandleF(gdp->addFloatTuple(GA_ATTRIB_POINT, "life", 1));
        m_age_h = GA_RWHandleF(gdp->addFloatTuple(GA_ATTRIB_POINT, "age", 1));
    }
    // TODO: Me quedo aqui
    // Groups:
    // Create justBorn group if needed:
    if (m_justBornGrp_prm)
    {
        if (gdp->findPointGroup(justBornGrpName) == 0)
            justBornGrp = gdp->newPointGroup(justBornGrpName, false);
    }
    else
    {
        if (gdp->findPointGroup(justBornGrpName))
            gdp->destroyPointGroup(justBornGrpName);
    }
    // Init time
    m_tinc = (chman->getSecsPerSample()) / prm_substeps; 
    lastCookTime = now;
    carryOnParticle = 0;
}

    OP_ERROR
SOP_Phenomenon::cookMySop(OP_Context &context)
{
    double currframe;
    const  GU_Detail	*collision;
    bool   changed0, changed1/*, changed2*/;
    int    parmsdirty=0;
    bool   useSourceCopy=false;
    bool   updateSourceAttrs=false;


#ifdef __DEBUG__
    cout << "Init cook ..." << endl;
#endif

    // Before we do anything, we must lock our inputs.  Before returning,
    //	we have to make sure that the inputs get unlocked.
    if (lockInputs(context) >= UT_ERROR_ABORT)
        return error();

    // Get current time and init
    // Now, indicate that we are time dependent (i.e. have to cook every
    //	time the current frame changes).
    OP_Node::flags().timeDep = 1;

    // Grab channel manager to get time info
    chman = OPgetDirector()->getChannelManager();
    // Current time and frame
    now = context.getTime();
    currframe = context.getFrame();

    // Look if any parameter has changed:
    for (int nparms = 0; nparms < NUMPARM; nparms++) parmsdirty += isParmDirty(nparms, now);
    // Get parameters values:
    GROUP(m_sourceGrpName_prm);
    prm_start        = START();
    prm_substeps     = SUBSTEPS();
    prm_randomEmit   = RANDOM_EMIT();
    prm_seed         = SEED();
    prm_birthType    = BIRTH_TYPE();
    prm_birth        = BIRTH(now);
    m_justBornGrp_prm  = JUSTBORN();
    m_life_prm         = LIFE(now);
    m_lifevar_prm      = LIFE_VAR(now);
    m_maxparticles_prm = MAX_PARTICLES();
    m_inheritvel_prm   = INHERIT_VEL(now);
    m_vel_prm[0]       = VELX(now); m_vel_prm[1] = VELY(now); m_vel_prm[2] = VELZ(now);
    m_var_prm[0]       = VARX(now); m_var_prm[1] = VARY(now); m_var_prm[2] = VARZ(now);
    m_force_prm[0]     = FX(now); m_force_prm[1] = FY(now); m_force_prm[2] = FZ(now);


    // Init particle system or solve it
    /*cout << "Start time = " << chman->getTime(prm_start) << endl;*/
    /*cout << "Current time = " << now << endl;*/
    // Init particle system
    if (currframe <= prm_start || !m_pParticleSystem)
    {
        lastCookTime = prm_start;
        initSystem();
        // TODO: Restart cache
    }
    // Solve particles!!!!
    else
    {
        // Marks inputs geo as used
        useInputSource(0, changed0, false);
        useInputSource(1, changed1, false);

        // Set up our source information...
        if (changed0 || parmsdirty)
        {
#ifdef __DEBUG__
            cout << "Init source geo ..." << endl;
#endif
            m_pOriginalSourceGdp = inputGeo(0, context);
            updateSourceAttrs = true;
            if (m_pOriginalSourceGdp == 0)
            {
                addError(SOP_ERR_INVALID_SRC, "");
                return error();
            }
        }
        // see if we need to create a copy of the source geometry
        if (prm_randomEmit)
            useSourceCopy = true;

        if (useSourceCopy && (m_pSourceCopyGdp.getNumPoints() == 0 || changed0))
        {
#ifdef __DEBUG__
            cout << "Copy  source geo ..." << endl;
#endif
            m_pSourceCopyGdp.clearAndDestroy();
            // FIXME: Is not better to make a duplicate here?
            //m_pSourceCopyGdp.copy(*m_pOriginalSourceGdp, GB_COPY_ONCE, false, true);
            const_cast<GU_Detail*>(m_pOriginalSourceGdp)->duplicate(m_pSourceCopyGdp);
        }

        // Random source geo
        if (prm_randomEmit)
        {
            m_pSourceCopyGdp.sortPointList((int)m_seed + int(currframe));
        }

        // Finally point source to copy if needed:
        if(useSourceCopy)
            m_pSourceGdp = &m_pSourceCopyGdp;
        else
        {
            m_pSourceGdp = m_pOriginalSourceGdp;
            m_pSourceCopyGdp.clearAndDestroy();
        }

        // Do we need to update attributes from source
        if(updateSourceAttrs)
        {
#ifdef __DEBUG__
            cout << "Get attributes from source geo ..." << endl;
#endif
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

        // Set up the collision detection object
        if (changed1)
        {
#ifdef __DEBUG__
            cout << "Prepare collision object ..." << endl;
#endif
            collision = inputGeo(1, context);
            if (collision)
            {
                m_pCollider = new GU_RayIntersect;
                m_pCollider->init(collision);
            }
            else m_pCollider = 0;
        }

        // Grab input group and notify handlers:
        if (cookInputGroups(context, 1) >= UT_ERROR_ABORT)
        {
            return error();
        }

        // Now cook the geometry up to our current time
        // Here, we could actually re-cook the source input to get a moving
        //	source...  But this is just an example ;-)

        /*currframe += 0.05;	// Add a bit to avoid floating point error*/
        /*while (lastCookTime < currframe)*/
        /*{*/
        /*#ifdef __DEBUG__*/
        /*cout << "Solve time step ..." << endl;*/
        /*#endif*/
        /*// Here we have to convert our frame number to the actual time.*/
        /*timeStep(chman->getTime(lastCookTime));*/
        /*lastCookTime += 1;*/
        /*}*/
        // Solve loop
#ifdef __DEBUG__
        cout << "Do particle system solve from " << lastCookTime << " to " << now << endl;
        cout << "Time increment: " << m_tinc << endl;
#endif
        /*for (double sampleTime = lastCookTime; sampleTime < now; sampleTime += m_tinc)*/
        for (int sample = 0; sample < prm_substeps; sample++)
        {
            double sampleTime = lastCookTime + (m_tinc * (sample));
#ifdef __DEBUG__
            cout << "Solve time step at time: " << sampleTime << endl;
#endif
            timeStep(sampleTime);
        }
        // Save last cook time
        lastCookTime = now;

        if (m_pCollider) delete m_pCollider;

        // Highlight all the birthed particles.  This call also clears the
        // selection at the beginning.  The argument "GU_SPoint" indicates
        // that we want a point selection.
        select(GU_SPoint);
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
        case 1:	return "Collision Object";
    }
    return "Unknown source";
}
