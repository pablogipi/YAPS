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

#define INT_PARM(name, idx, vidx, t)	\
    return evalInt(name, &myOffsets[idx], vidx, t);

#define FLT_PARM(name, idx, vidx, t)	\
    return evalFloat(name, &myOffsets[idx], vidx, t);

class GEO_ParticleVertex;
class GEO_PrimParticle;
class GU_RayIntersect;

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
        int			moveParticle(GA_Offset ptoff, const UT_Vector3 &force, double sampleTime);

        void		        initSystem();
        void		        timeStep(double sampleTime);

        // Method to cook geometry for the SOP
        virtual OP_ERROR	cookMySop(OP_Context &context);

    private:
        const                   GU_Detail        *m_pOriginalSourceGdp; // Original source geometry
        const                   GU_Detail        *m_pSourceGdp;         // Source geometry that will be used
        GU_Detail               m_pSourceCopyGdp;      // Copy of the source geo, i ncase we need to manipulate it
        GA_Index                     m_sourceNum; // Source point to birth from
        GU_RayIntersect         *m_pCollider;
        GEO_PrimParticle	*m_pParticleSystem;
        CH_Manager		*chman; // Channel manager has time info for us
        //double                  timeStep;               // Frame time step. 1 / $FPS
        double                  m_tinc;         // Simulation time increment. secsPerSample / substeps
        double                  now;             // Current cook time
        double                   lastCookTime;    // Last cooked time
        uint                    m_particleIndexIt;         // Index iterator to add particles id
        uint                    m_seed;            // Sim seed
        float                   carryOnParticle; // Decimal part of particle generation. Used for time based birth.

        // Attributes
        //GB_AttributeRef	        sourceVelAttr;		// Velocity attrib in source
        //GB_AttributeRef	        vAttr;	                // My velocity attribute
        //GB_AttributeRef	        lifeAttr;		// My life attribute
        //GB_AttributeRef	        idAttr;		        // My id attribute
        GA_ROHandleV3	        m_sourcev_h;		// Velocity attrib in source
        GA_RWHandleV3	        m_v_h;	                // My velocity attribute
        GA_RWHandleF	        m_life_h;		// My life attribute
        GA_RWHandleF            m_age_h;
        GA_RWHandleI	        m_id_h;		        // My id attribute

        static int		*myOffsets;

        // Groups
        /// This is the group of geometry to be manipulated by this SOP and cooked
        /// by the method "cookInputGroups".
        const GA_PointGroup	*sourceGrp;
        static const char       *justBornGrpName;       // Just born point group
        GA_PointGroup           *justBornGrp;           

        // Parameters
        static const int        NUMPARM;                // Number of parameters
        // Names
        static PRM_Name         names[];
        static PRM_Name         simSwitcherName;
        static PRM_Name         emisionNames[];
        static PRM_Name         simNames[];
        static PRM_Name         noiseNames[];
        static PRM_Name         fluidNames[];
        static PRM_Name         ptcNames[];
        static PRM_Name         attributesNames[];
        // Defaults
        static PRM_Default      defaults[];
        static PRM_Default      simSwitcherDefaults[];
        static PRM_Default      emisionDefaults[];
        static PRM_Default      simDefaults[];
        static PRM_Default      noiseDefaults[];
        static PRM_Default      fluidDefaults[];
        static PRM_Default      ptcDefaults[];
        static PRM_Default      attributesDefaults[];
        // Ranges
        static PRM_Range        substeps_range; 
        static PRM_Range        life_range; 
        static PRM_Range        lifevar_range; 
        static PRM_Range        maxparticles_range; 
        // Menus
        static PRM_ChoiceList   birthType_menu;
        static PRM_Item         birthType_menu_items[];
        // Help
        static const char       *start_help, *substeps_help, *seed_help, *randomEmit_help, 
                     *birthType_help, *birth_help, *justBornGrp_help, *life_help, *lifevar_help,
                     *maxparticles_help;
                      
        static const char       *inheritvel_help, *vel_help, *var_help, *force_help;
        // Disable
        //static PRM_DisableList  createattrbs_disable, snaptoplane_disable;
        // Evaluation functions
        inline void     GROUP(UT_String         &str) { evalString(str, "group", 0, 0); }

        inline int		START()                       { return evalInt("start", 0, 0); }
        inline int		SUBSTEPS()                    { return evalInt("substeps", 0, 0); }
        inline int		SEED()                        { return evalInt("seed", 0, 0); }
        inline bool		RANDOM_EMIT()                 { return evalInt("randomEmit", 0, 0); }
        inline int		BIRTH_TYPE()                  { return evalInt("birthType", 0, 0); }
        inline int		BIRTH(float           t)      { return evalInt("birth", 0, t); }
        inline bool		JUSTBORN()                    { return evalInt("justBornGrp", 0, 0); }
        inline float		LIFE(float        t)      { return evalFloat("life", 0, t); }
        inline float		LIFE_VAR(float    t)      { return evalFloat("lifevar", 0, t); }
        inline int		MAX_PARTICLES()               { return evalInt("maxparticles", 0, 0); }
        inline float		INHERIT_VEL(float t)      { return evalFloat("inheritvel", 0, t); }
        inline float		VELX(float        t)      { return evalFloat("vel", 0, t); }
        inline float		VELY(float        t)      { return evalFloat("vel", 1, t); }
        inline float		VELZ(float        t)      { return evalFloat("vel", 2, t); }
        inline float		VARX(float        t)      { return evalFloat("var", 0, t); }
        inline float		VARY(float        t)      { return evalFloat("var", 1, t); }
        inline float		VARZ(float        t)      { return evalFloat("var", 2, t); }
        inline float		FX(float          t)      { return evalFloat("force", 0, t); }
        inline float		FY(float          t)      { return evalFloat("force", 1, t); }
        inline float		FZ(float          t)      { return evalFloat("force", 2, t); }
        // Values
        // TODO: tener variables para cada parametro.
        // Segiur la misma inicializacion que en Mesh Deformer
        UT_String               m_sourceGrpName_prm;
        bool                    m_justBornGrp_prm, prm_randomEmit;
        int                     prm_start, prm_substeps, prm_seed, prm_birthType, prm_birth, m_maxparticles_prm;
        float                   m_life_prm, m_lifevar_prm, m_inheritvel_prm, m_vel_prm[3], m_var_prm[3], m_force_prm[3];





        // This variable is used together with the call to the "checkInputChanged"
        // routine to notify the handles (if any) if the input has changed.
        GU_DetailGroupPair	 myDetailGroupPair;
};

#endif
