#ifndef __SOP_YAPS_h__
#define __SOP_YAPS_h__

#include <UT/UT_DSOVersion.h>
#include <SOP/SOP_Node.h>

#include "YAPS_Types.h"
#include <memory>
#include <map>
#include <DEP/DEP_MicroNode.h>
#include "profile.h"


#define INT_PARM(name, idx, vidx, t)	\
    return evalInt(name, &myOffsets[idx], vidx, t);

#define FLT_PARM(name, idx, vidx, t)	\
    return evalFloat(name, &myOffsets[idx], vidx, t);

#define BUILDSTAMP ( __DATE__ " " __TIME__ )



class GEO_ParticleVertex;
class GEO_PrimParticle;
class GU_RayIntersect;
class UT_AutoInterrupt;

class Field;

using pgp::Profile;
using pgp::ProfileHDK;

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

/// Simulation state that lives outside the geometry. Stored with each cached
/// frame so a simulation resumed from that frame continues exactly as before.
struct SimState
{
    uint                nextId = 0;     // m_particleIndexIt
    uint                seed = 0;       // m_seed
    UT_Array<GA_Index>  emitterSrcPt;   // Emitter::sourceptnum
    UT_Array<unsigned>  colliderSeeds;  // Field seeds
    UT_Array<unsigned>  fieldSeeds;
    /// The private "emitterindex" point attribute, in point index order:
    /// GU_Detail::duplicate() doesn't copy private attributes.
    UT_Array<int>       emitterIndex;
};

/*! \class Cache
 *  \brief In-memory cache of simulated frames, keyed by frame.
 *
 *  The cache describes one run of the simulation: reset() it whenever
 *  something that changes the result changes (parameters, inputs). Limits
 *  drop the earliest frames first.
 */
class Cache
{
    public:
        void setLimits( int max_frames, exint max_mem_bytes ) {
            m_max_frames = max_frames;
            m_max_mem = max_mem_bytes;
            enforceLimits();
        }
        void reset() {
            m_frames.clear();
            m_mem = 0;
        }
        bool  isEmpty() const     { return m_frames.empty(); }
        int   firstFrame() const  { return isEmpty() ? 0 : m_frames.begin()->first; }
        int   lastFrame() const   { return isEmpty() ? 0 : m_frames.rbegin()->first; }
        int   numFrames() const   { return int( m_frames.size() ); }
        exint memoryUsage() const { return m_mem; }

        bool has( int frame ) const {
            return m_frames.find( frame ) != m_frames.end();
        }
        /// Latest cached frame at or before \p frame.
        bool latestAtOrBefore( int frame, int &cached ) const {
            auto it = m_frames.upper_bound( frame );
            if( it == m_frames.begin() )
                return false;
            --it;
            cached = it->first;
            return true;
        }
        const GU_Detail *detail( int frame ) const {
            auto it = m_frames.find( frame );
            return it != m_frames.end() ? it->second.gdh.gdp() : 0;
        }
        const SimState *state( int frame ) const {
            auto it = m_frames.find( frame );
            return it != m_frames.end() ? &it->second.state : 0;
        }

        /// Store a copy of \p src as \p frame (replacing it if cached).
        void store( int frame, const GU_Detail &src, const SimState &state ) {
            auto old = m_frames.find( frame );
            if( old != m_frames.end() ) {
                m_mem -= old->second.mem;
                m_frames.erase( old );
            }
            Entry e;
            GU_Detail *copy = new GU_Detail;
            copy->duplicate( src );
            e.gdh.allocateAndSet( copy, true );
            e.state = state;
            e.mem = copy->getMemoryUsage( true );
            m_mem += e.mem;
            m_frames.emplace( frame, e );
            enforceLimits();
        }

    private:
        struct Entry {
            GU_DetailHandle gdh;
            SimState        state;
            exint           mem = 0;
        };
        void enforceLimits() {
            // Keep at least the newest frame
            while( m_frames.size() > 1 &&
                    ( ( m_max_frames > 0 && int( m_frames.size() ) > m_max_frames ) ||
                      ( m_max_mem > 0 && m_mem > m_max_mem ) ) ) {
                m_mem -= m_frames.begin()->second.mem;
                m_frames.erase( m_frames.begin() );
            }
        }

        std::map<int, Entry> m_frames;
        exint                m_mem = 0;
        int                  m_max_frames = 0;   // 0: no limit
        exint                m_max_mem = 0;      // bytes, 0: no limit
};



class SOP_YAPS : public SOP_Node
{
    public:
        SOP_YAPS(OP_Network *net, const char *name, OP_Operator *op);
        virtual ~SOP_YAPS();

        static PRM_Template     myTemplateList[];
        static OP_Node		*myConstructor(OP_Network*, const char *, OP_Operator *);

        static bool approveUserFloatIntAttribsOnlyCB (const GA_Attribute * 	atr, void * data);	 
        static bool approveUserFloatIntScalarVectorAttribsOnlyCB  (const GA_Attribute * 	atr, void * data);	 
        /**
            * @brief Callback function for color preview ramp 
            *
            * @param data Node callback owner
            * @param index index of choosen option from a menu
            * @param time evaluatio ntime for parameter
            * @param tplate template for parameter caller
            *
            * @return 1 if UI needs to be updated
         */
        static int rampPresetsCallback (void *data, int index, fpreal32 time, const PRM_Template *tplate);	 

        /**
            * @brief Callback function to show outliner in a window
            *
            * @param data Node callback owner
            * @param index index of choosen option from a menu
            * @param time evaluatio ntime for parameter
            * @param tplate template for parameter caller
            *
            * @return 1 if UI needs to be updated
         */
        static int showOutlinerCallback (void *data, int index, fpreal32 time, const PRM_Template *tplate);
        static int clearCacheCallback (void *data, int index, fpreal32 time, const PRM_Template *tplate);
        /// Middle-mouse node info: cached frame range and memory
        void getNodeSpecificInfoText (OP_Context &context, OP_NodeInfoParms &iparms) override;
        /// Keep a "YAPS cache: ..." line in the node comment (other comment
        /// lines are kept). Turn on "Show comment in Network" to see it.
        void updateCacheComment ();
        /// Called by m_inputsmicronode when a source's data was dirtied by
        /// an edit: the cached frames belong to an older simulation.
        void sourcesModified (const DEP_MicroNode &src);	 

        /**
            * @brief Get emitter internal data
            *
            * @param index index for emitter to lookup
            *
            * @return Emitter
         */
        const Emitter* getEmitter( const uint index ) const {return m_emitters(index);} 
        
        /**
            * @brief Get collider internal data
            *
            * @param index index for collider to lookup
            *
            * @return Field
         */
        const Field* getCollider( const uint index ) const {return m_colliders(index);} 

        /**
            * @brief Get field internal data
            *
            * @param index index for field to lookup
            *
            * @return Field
         */
        const Field* getField( const uint index ) const {return m_fields(index);} 

        /**
            * @brief Get number of emitters
            *
            * @return Number of emitters in node parameters
         */
        int getNEmitters( ) const {return m_emitters.entries();} 

        /**
            * @brief Get number of colliders
            *
            * @return Number of colliders in node parameters
         */
        int getNColliders( ) const {return m_colliders.entries();} 

        /**
            * @brief Get number of fields
            *
            * @return Number of fields in node parameters
         */
        int getNFields( ) const {return m_fields.entries();} 
        
    protected:

        /**
            * @brief Update parameters flags and return if something has been
            * changed
            *
            * @return Whether or not parameters flags has been changes.
         */
        virtual bool	 updateParmsFlags() override;
    
        virtual const char      *inputLabel(unsigned idx) const;
        virtual int      isRefInput(unsigned idx) const;
        /** This method is created so that it can be called by handles.  
         * It only cooks the input group of this SOP.  
         * The geometry in this group is the only geometry manipulated by this SOP.
         */
        virtual OP_ERROR cookInputGroups(OP_Context &context, int alone = 0);


        /**
            * @brief Emit next particle 
            *
            * Do all the job to emit a new particle and add it to the particle
            * system setting all attributes according.
            *
            * @param emitterIndex index for emitter to be used
            * @param sampleTime at what time we are emitting
            * @param doRandom generate a random index for emission
            *
            * @return bool
         */
        bool birthParticle(const uint emitterIndex, const double sampleTime, const bool doRandom=false);

        /**
            * @brief Initialise particle systems data structures. 
            *
            * Initialise simulation getting all needed data ready for solving
            * - Reset GDP
            * - Create attributes
            * - Create groups
            * - Add emitters
            *
            * @param context to current sample
            *
            * @return bool
         */
        bool initSystem(OP_Context &context);

        /**
            * @brief Solve current time step 
            *
            * This is the main function that do all the stuff needed in every
            * time step of the simulation:
            * - Reset data for time step
            * - Emit
            * - Process particles
            * - Remove death particles
            *
            * @param sampleTime current simulation time
            *
            * @return bool
         */
        bool timeStep(double sampleTime);


        /**
            * @brief Release all resources used in the time step
            *
            * Release all resources used in the time step and not needed
            * for next steps.
            *
            * @param sample current simulation frame sample (subsample)
            * @param force force release time non dependent resources
            *
            * @return bool
         */
        bool timeStepGarbageCollector( const unsigned sample=0, const bool force=false );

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

        /**
            * @brief Get simulation outliner string.
            *
            * This is needed mainly for callbacks funciton being able to
            * retrieve and modify internal simulation outliner
            *
            * @return UT_String reference
         */
        UT_String& getOutliner();

    private:
        static            const char *m_version;
        static            const char  *m_labelversion;
        GEO_PrimParticle  *m_pParticleSystem;
        CH_Manager        *chman; // Channel manager has time info for us
        OP_CommandManager *cmdman; // Command manager has time info for us
        //double                  timeStep;               // Frame time step. 1 / $FPS
        double            m_tinc;         // Simulation time increment. secsPerSample / substeps
        double            m_now;             // Current cook time
        double            m_nowframe;             // Current cook frame
        int               m_sample; // Current subsample in simulation step. 0 first sample, greater for subsampling
        bool              m_guideparmsready;  // Parameters cached by a cook; guides use them
        /// The simulation lives in this detail, owned by the node. Houdini may
        /// give the SOP a different (empty) output detail on any cook, so the
        /// output is a copy of this one, made at the end of every cook.
        std::unique_ptr<GU_Detail> m_simdetail;
        bool              m_inputsmodified;    // Set by sourcesModified(), invalidates the cache
        /// Depends on the data of every source SOP (inputs, emitters,
        /// colliders, fields, terrain), like DOPs' simulation micro-node
        std::unique_ptr<DEP_MicroNode> m_inputsmicronode;
        void registerSources ();
        bool              m_reset;            // Whether or not to reset the system. Use to initialise many areas
        double            m_lastCookTime;    // Last cooked time
        uint              m_particleIndexIt;         // Index iterator to add particles id
        uint              m_seed;            // Sim seed, this change everytime a rand is generated
        ResetFlags        m_parmsdirty; /// Whether or not certain parameters force resets

        /// Attributes
        GA_RWHandleI            m_emitterindex_h;		        // My emitter index, internal attr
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
        GA_RWHandleV3           m_colP_h;		        // Collision normal attr
        GA_RWHandleV3           m_colUVW_h;		        // Collision normal attr
        GA_RWHandleF            m_speed_h;		        // Speed attr
        GA_RWHandleV3           m_N_h;		        //Normal attr
        GA_RWHandleF            m_mass_h;		        // Mass attr
        GA_RWHandleF            m_drag_h;		        // Drag attr
        GA_RWHandleF            m_bounciness_h;		        // Bounciness attr
        GA_RWHandleF            m_friction_h;		        // Friction attr
        GA_RWHandleV3            m_prevclr_h;		        // Preview color attr
        GA_RWHandleV3            m_srcclr_h;		        // Source color attr
        GA_ROHandleF            m_prevattrf_h;          // Float custom preview attr
        GA_ROHandleV3            m_prevattrv_h;          // Vector custom preview attr

        /// Emitter and fields
        UT_Array<Emitter*>   m_emitters;
        UT_Array<Field*>     m_colliders;
        UT_Array<Field*>     m_fields;

        // Terrain
        //SOP_Node *m_terrainsopnode = 0;
        //GU_ConstDetailHandle m_terraingdp_hnd; // Handler for terrain gdp
        Terrain             m_terrain;

        /// Dead particles group
        GA_ElementGroup *m_pDeadParticles_grp; 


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

        /**
            * @var m_gravity
            * Gravity acceleration
         */
        UT_Vector3 m_gravity;

        /**
            * @var m_particles_range
            * Range to index all particles in the system
         */
        GA_Range m_particles_range;
        
        /**
            * @var m_particles_splitrange
            * Splitable range to index all particles in the system
         */
        GA_SplittableRange *m_particles_splitrange;


        /**
            * @var m_domainOnverseXform
            * Domain inverse transform
         */
        // TODO: cache needs to be something more complex, a class, with this
        // array of frames, what is the first and last frames cached, cache is
        // always sequential, max size, functions to append new frame, retrieve
        // cache from current frame, clear cache, return when there is no cached
        // data, etc ...
        //UT_Array<GU_DetailHandle> m_cache;
        Cache m_cache;

        // Groups
        /// This is the group of geometry to be manipulated by this SOP and cooked
        /// by the method "cookInputGroups".
        static                     const char       *m_justborngrp_name;       // Just born point group
        GA_PointGroup              *m_pjustborngrp;
        UT_Array<GA_ElementGroup*> m_emittersgrps;

        //
        // UI
        //

        // Multi parms templates
        // Emitters
        static PRM_Template m_emitter_parms[];
        // Colliders
        static PRM_Template m_collider_parms[];
        // Fields
        static PRM_Template m_field_parms[];
        //static const int        NUMPARM;                // Number of parameters
        // Names
        static PRM_Name         m_names[];
        static PRM_Name         m_simSwitcher_names;
        static PRM_Name         m_emitters_names[];
        static PRM_Name         m_colliders_names[];
        static PRM_Name         m_fields_names[];
        static PRM_Name         m_simulation_names[];
        static PRM_Name         m_simulation_ground_names[];
        static PRM_Name         m_simulation_terrain_names[];
        static PRM_Name         m_simulation_domain_names[];
        static PRM_Name         m_solver_names[];
        static PRM_Name         m_attributes_names[];
        static PRM_Name         m_cvex_names[];
        static PRM_Name         m_visualization_names[];
        // Defaults
        static PRM_Default      m_defaults[];
        static PRM_Default      m_zeroVectorDefaults[];
        static PRM_Default      m_zeroPairDefaults[];
        static PRM_Default      m_zeroOnePairDefaults[];
        static PRM_Default      m_oneVectorDefaults[];
        static PRM_Default      m_simSwitcherDefaults[];
        static PRM_Default      m_simulationWorldCollidersSwitcherDefaults[];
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
        static PRM_Range        m_110R_range; 
        static PRM_Range        m_02R_range; 
        static PRM_Range        m_substeps_range; 
        static PRM_Range        m_life_range; 
        static PRM_Range        m_lifevar_range; 
        static PRM_Range        m_maxparticles_range; 
        // Menus
        static PRM_ChoiceList   m_emittype_menu;
        static PRM_Item         m_emittype_menu_items[];
        static PRM_ChoiceList   m_collisiontype_menu;
        static PRM_Item         m_collisiontype_menu_items[];
        static PRM_ChoiceList   m_debug_menu;
        static PRM_Item         m_debug_menu_items[];
        static PRM_ChoiceList   m_collisionbehaviour_menu ;
        static PRM_Item         m_collisionbehaviour_menu_items[];
        static PRM_ChoiceList   m_emitterattrib_menu;
        static PRM_ChoiceList   m_emitterpointattribs_menu;
        static PRM_ChoiceList   m_emitterpointgroups_menu;
        static PRM_ChoiceList   m_prevclrattr_menu ;
        static PRM_Item         m_prevclrattr_menu_items[];
        static PRM_ChoiceList   m_prevclrcustomattr_menu ;
        static PRM_ChoiceList   m_prevclrramppresets_menu ;
        static PRM_Item         m_prevclrramppresets_menu_items[];
        static PRM_ChoiceList   m_fieldtype_menu;
        static PRM_Item         m_fieldtype_menu_items[];
        static PRM_ChoiceList   m_fieldbehaviour_menu ;
        static PRM_Item         m_fieldbehaviour_menu_items[];
        static PRM_ChoiceList   m_fieldapply_menu ;
        static PRM_Item         m_fieldapply_menu_items[];
        static PRM_ChoiceList   m_fieldadvecttype_menu ;
        static PRM_Item         m_fieldadvecttype_menu_items[];
        static PRM_ChoiceList   m_fieldgrp_menu ;
        static PRM_ChoiceList   m_fieldvelgrp_menu ;
        // Help
        static const char       *m_start_help, *m_substeps_help; 
        static const char       *m_enableemitter_help, *m_emituseinput_help, *m_emitsoppath_help;
        static const char      *m_emitrandom_help, *m_emittype_help, *m_emitattr_help, *m_birth_help, *m_life_help;
        static const char      *m_bounciness_help, *m_friction_help;
        static const char       *m_accurateemit_help;

        static const char       *m_enablecollider_help, *m_collideruseinput_help, *m_collidersoppath_help;
        static const char       *m_collisiontype_help, *m_collisionbehaviour_help, *m_collisiongrp_help;
        static const char       *m_collisionvelgrp_help;
        static const char       *m_collisionthreshold_help, *m_collisionoffset_help;
        static const char       *m_collisionroughness_help, *m_collisionbounciness_help, *m_collisionfriction_help;

        static const char       *m_enablefield_help, *m_fielduseinput_help, *m_fieldsoppath_help;
        static const char       *m_fieldtype_help, *m_fieldbehaviour_help, *m_fieldgrp_help;
        static const char       *m_scalefield_help, *m_fielddir_help, *m_invertfield_help, *m_accuratefield_help;
        static const char       *m_fieldapply_help, *m_fielddistscale_help, *m_fieldmaxdist_help;
        static const char       *m_fieldscaleramp_help, *m_fieldadvecttype_help;

        static const char       *m_scalecolvel_help, *m_invertcollider_help, *m_accuratecollider_help;
        
        static const char       *m_lifevar_help, *m_inheritvel_help, *m_vel_help, *m_var_help, *m_inheritattribs_help;
        static const char       *m_inheritgroups_help;
        static const char       *m_gravity_help, *m_useground_help, *m_groundheight_help, *m_groundbehaviour_help;
        static const char       *m_useterrain_help, *m_terrainsoppath_help, *m_terrainbehaviour_help;
        static const char       *m_terrainroughness_help, *m_terrainbounciness_help, *m_terrainfriction_help;
        static const char       *m_usedomain_help, *m_domaincenter_help, *m_domainrotate_help, *m_domainsize_help, *m_domainbehaviour_help;
        static const char       *m_domainx_help, *m_domainnegx_help, *m_domainy_help, *m_domainnegy_help, *m_domainz_help, *m_domainnegz_help;
        static const char       *m_groundroughness_help, *m_groundbounciness_help, *m_groundfriction_help, *m_domainroughness_help, *m_domainbounciness_help, *m_domainfriction_help;
        static const char       *m_justborngrp_help, *m_emittersgrp_help, *m_emittersgrpprefix_help; 
        static const char       *m_stateattrs_help, *m_collisionattrs_help, *m_collisionattrspersist_help, *m_speed_help;
        static const char       *m_seed_help, *m_maxparticles_help, *m_goalvel_help, *m_createpartprim_help, *m_debug_help;
        static const char       *m_nomulti_help;
        static const char       *m_ignoremass_help, *m_mass_help, *m_ignoredrag_help, *m_drag_help;
        static const char       *m_outputoutliner_help, *m_showoutliner_help, *m_outputprofile_help;
        static const char       *m_enableguides_help, *m_groundsize_help, *m_grounddiv_help, *m_domaindiv_help;
        static const char       *m_enableprevclr_help, *m_prevclrattr_help, *m_prevclrcustomattr_help, *m_prevclrattrremap_help, *m_prevclrramp_help;
                      
        static UT_StringArray resetSystemParmsNames, resetSystemEmittersParmsNames, resetSystemCollidersParmsNames, resetSystemFieldsParmsNames;
        static UT_StringArray resetVisualizationParmsNames;

        // Disable
        static PRM_Conditional  m_enableemit_disable, m_emitsoppath_disable, m_emitrandom_disable, m_emittypepoints_disable;
        static PRM_Conditional  m_enablecollider_disable, m_collidersoppath_disable, m_invertcollider_disable;
        static PRM_Conditional  m_enablefield_disable, m_fieldsoppath_disable, m_invertfield_disable;
        static PRM_Conditional  m_fieldapply_disable, m_fieldmaxdist_disable, m_fieldscaleramp_disable;
        static PRM_Conditional  m_collisionbounce_disable;
        static PRM_ConditionalSwitcher   m_simulationworldcollisionsswitch_disable;
        static PRM_Conditional  m_groundsize_disable, m_grounddiv_disable, m_domaindiv_disable;
        static PRM_Conditional  m_enableprevclr_disable, m_prevclrcustomattr_disable, m_prevclrramp_disable;
        static PRM_Conditional  m_prevclrremap_disable;
        static PRM_Conditional  m_useground_disable, m_usedomain_disable, m_useterrain_disable, m_usegroundbounce_disable, m_usedomainbounce_disable;
        static PRM_Conditional  m_emittersgrpprefix_disable;
        static PRM_Conditional  m_mass_disable, m_drag_disable;

        // Spare data
        static PRM_SpareData    previewColorRampSpare;
        static PRM_SpareData    scaleFieldRampSpare;

        // Values
        int                     m_start_prm, m_substeps_prm, m_seed_prm;
        int                     m_nemitters_prm;
        UT_Array<int>           m_enableemitter_prm, m_emituseinput_prm, m_emittype_prm, m_emitrandom_prm;
        UT_Array<int>           m_birth_prm, m_accurateemit_prm;
        UT_Array<fpreal32>      m_life_prm, m_lifevar_prm, m_inheritvel_prm;
        UT_Array<fpreal32>      m_bounciness_prm, m_friction_prm;
        UT_Array<UT_Vector3>    m_vel_prm, m_var_prm;
        UT_Array<UT_String>     m_emitsoppath_prm, m_emitattr_prm, m_inheritattribs_prm, m_inheritgroups_prm;
        int                     m_ncolliders_prm;
        UT_Array<int>           m_enablecollider_prm, m_collideruseinput_prm, m_collisiontype_prm;
        UT_Array<int>           m_accuratecollider_prm, m_collisionbehaviour_prm, m_invertcollider_prm;
        UT_Array<UT_String>     m_collidersoppath_prm, m_collisiongrp_prm, m_collisionvelgrp_prm;
        UT_Array<fpreal32>      m_collisionthreshold_prm, m_collisionoffset_prm, m;
        UT_Array<fpreal32>      m_collisionroughness_prm, m_collisionbounciness_prm, m_collisionfriction_prm;
        UT_Array<fpreal32>      m_scalecolvel_prm;
        int                     m_nfields_prm;
        UT_Array<int>           m_enablefield_prm, m_fielduseinput_prm, m_fieldtype_prm, m_fieldadvecttype_prm;
        UT_Array<int>           m_accuratefield_prm, m_fieldbehaviour_prm, m_invertfield_prm, m_fieldapply_prm;
        UT_Array<fpreal32>      m_scalefield_prm, m_fielddistscale_prm, m_fieldmaxdist_prm;
        UT_Array<UT_Ramp>       m_fielddistscaleramp_prm;
        UT_Array<UT_Vector3>    m_fielddir_prm;
        UT_Array<UT_String>     m_fieldsoppath_prm, m_fieldgrp_prm;
        int                     m_debug_prm, m_maxparticles_prm, m_enableguides_prm, m_groundsize_prm;
        int                     m_grounddiv_prm, m_domaindiv_prm, m_useground_prm, m_groundbehaviour_prm;
        int                     m_usedomain_prm, m_domainbehaviour_prm, m_domainx_prm, m_domainnegx_prm;
        int                     m_domainy_prm, m_domainnegy_prm, m_domainz_prm, m_domainnegz_prm;
        float                   m_gravity_prm[3];
        float                   m_groundheight_prm, m_domaincenter_prm[3], m_domainrotate_prm[3], m_domainsize_prm[3];
        float                   m_groundroughness_prm, m_groundbounciness_prm, m_groundfriction_prm, m_domainroughness_prm, m_domainbounciness_prm, m_domainfriction_prm;
        int                     m_useterrain_prm, m_terrainbehaviour_prm;
        float                   m_terrainroughness_prm, m_terrainbounciness_prm, m_terrainfriction_prm;
        UT_String               m_terrainsoppath_prm;
        bool                    m_justborngrp_prm, m_emittersgrp_prm;
        UT_String               m_emittersgrpprefix_prm;
        float                   m_goalvel_prm, m_mass_prm, m_drag_prm;
        int                     m_ignoremass_prm, m_ignoredrag_prm, m_nomulti_prm;
        bool                    m_stateattrs_prm, m_collisionattrs_prm, m_collisionattrspersist_prm, m_speed_prm, m_createpartprim_prm;
        int                     m_outputoutliner_prm, m_showoutliner_prm, m_outputprofile_prm;
        int                     m_cachesim_prm, m_cachemaxframes_prm, m_cachemaxmem_prm, m_cachecomment_prm;
        int                     m_enableprevclr_prm, m_prevclrattr_prm, m_prevclrattrremapmin_prm, m_prevclrattrremapmax_prm;
        int                     m_prevclrramppresets_prm; 
        UT_String               m_prevclrcustomattr_prm;
        UT_Ramp                 m_prevclrramp_prm;

        // Colors
        static const UT_Color   m_R, m_G, m_B, m_init_clr,  m_sim_clr, m_reset_clr;

        // For profiling
        ProfileHDK              m_timer; //Simple timer for profiling

        // Outliner
        UT_String                m_outliner;






        // This variable is used together with the call to the "checkInputChanged"
        // routine to notify the handles (if any) if the input has changed.
        //GU_DVersionetailGroupPair	 myDetailGroupPair;

        /**
            * @brief Get node parameters values
            *
            * @param now time to sample parameters
            *
            * @return struct with all flags indicating what areas of the
            * operator need to be reset
         */
        ResetFlags updateParametersValues (double now);
        /// True if a parameter that forces a reset was edited. Animated
        /// (time-dependent) parameters are expected to change and don't count.
        /// \p inst replaces '#' in multiparm names (1-based).
        bool isResetParmDirty (const char *name, int inst, double now);
        /// Simulation state kept outside the geometry, for the cache
        void saveSimState (SimState &state) const;
        void restoreSimState (const SimState &state);
        /// Replace the simulation with cached \p frame and resume from there
        bool restoreFromCache (int frame, UT_String &why);
        /// After the simulation detail's contents were replaced: rebind every
        /// attribute handle, group and emitter attribute map to it by name.
        bool rebindSimDetail (UT_String &why);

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
            * @param info object to manage multithreading. Needed to lock some
            * parts
            *
            * @return void
         */
        void updateParticleAttributes (ParticleProperties &properties, 
                const GA_Offset ptOffset, const UT_JobInfo *info=0);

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
            * @brief Solve collisions with simulation terrain 
            *
            * Check whether or not particle has collided with simulation terrain.
            * If collision has happened update velocity according and fix
            * particle position.
            * This function updates pos and vel from the parameters
            *
            * @param properties particle properties
            *
            * @return true if collision has happened
         */
        bool solveTerrainCollision (ParticleProperties &properties);

        /**
            * @brief Detect collisions with simulation terrain 
            *
            * Check whether or not particle has collided with simulation terrain.
            * If collision has happened update colN according.
            *
            * @param properties particle properties
            *
            * @return true if collision has happened
         */
        bool detectTerrainCollision ( ParticleProperties &properties );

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
            * @brief Reset all attributes handlers 
            *
            * @return void
         */
        void resetAttribsHandlers ();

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

        /**
            * @brief Add emitters to the simulation 
            *
            * Go trough all possible emitters and intiate data structures.
            * Also create all needed inherited attributes.
            *
            * @param context to current sample
            *
            * @return bool
         */
        bool addEmitters (OP_Context &context);

        /**
            * @brief Update all emitters data for current sample time 
            *
            * This is similar to addEmitters() but it only updates data sampling
            * emitters geo for current sample time.
            *
            * @param sample sample substep number
            * @param start frame time context
            * @param start_cur current sample start time context. Optional only used for
            * accurate emitters
            *
            * @return bool
         */
        bool updateEmitters (const uint sample, const OP_Context &start, const OP_Context *start_cur=0);

        /**
            * @brief Update emitter data 
            *
            * Analise emitter geometry and update data structures.
            * This is needed to actually use the emitter in the simulation.
            *
            * @param index index of emitter to update
            * @param emitterGdp detail for the emitter geo. Usually from
            * inputGeo()
            *
            * @return bool
         */
        bool updateEmitter (const uint index, const GU_Detail *emitterGdp=0);

        /**
            * @brief Update collider data, cooking colliders at certain
            * contexts. 
            *
            * Analise emitter geometry and update data structures.
            * This is needed to actually use the emitter in the simulation.
            * This version of the function allows to update details at certain
            * contexts/times.
            * Geometry update will only be done if emitter is time dependent and
            * if sample is greater than 0, emitter needs to be set as accurate.
            *
            * @param index index of emitter to update
            * @param start frame time context
            * @param start_cur current sample start time context. Optional only used for
            * accurate emitters
            * @param sample sample substep number.  Optional only used for
            * accurate colliders
            *
            * @return bool
         */
        bool updateEmitter (const uint index, const OP_Context &start, const OP_Context *start_cur=0,
                const uint sample=0);

        /**
            * @brief Check whether or not the given attribute exists in a detail 
            *
            * Given a pointer to an attribute, GA_Attribue, check if it exists
            * in another detail.
            * Usually the pointer is coming from a different GDP gdp and we just
            * want to know if it exists with the same properties in another gdp.
            *
            * @param attr pointer to the attribute
            * @param targetGdp gdp to scan
            *
            * @return bool
         */
        bool attrExistsInGdp (const GA_Attribute *attr, const GU_Detail *targetGdp);

        /**
            * @brief Replicate attribute from into another GDP 
            *
            * From an attribute pointer, creates an attribute with same
            * properties into another GDP
            *
            * @param attr attribute to replicate
            * @param targetGdp gdp to create attribute onto
            *
            * @return GA_Attribute pointer, 0 if error.
         */
        GA_Attribute  *replicateAttrIntoGdp (const GA_Attribute *attr, GU_Detail *targetGdp);

        /**
            * @brief Do all particle emission 
            *
            * Traverse all emitters to make all the particle emission
            *
            * @param sampleTime
            *
            * @return bool
         */
        bool emit (const double sampleTime);

        /**
            * @brief Add colliders to the simulation 
            *
            * Go trough all possible colliders and initiate data structures.
            *
            * @param context to current sample
            *
            * @return bool
         */
        bool addColliders (OP_Context &context);

        /**
            * @brief Update all colliders data for current sample time 
            *
            * @param start frame time context
            * @param end frame end time context
            * @param sample sample substep number.  Optional only used for
            * accurate colliders
            * @param start_cur current sample start time context. Optional only used for
            * accurate colliders
            * @param end_cur current sample end time context. Optional only used for
            * accurate colliders
            * @param aux_cur current sample aux time context. Optional only used for
            * accurate colliders
            *
            * @return bool
         */
        bool updateColliders (const OP_Context &start, const OP_Context &end, 
                const uint sample=0, const OP_Context *start_cur=0, 
                const OP_Context *end_cur=0, const OP_Context *aux_cur=0);

        /**
            * @brief Update collider data 
            *
            * Analise collider geometry and update data structures.
            * This is needed to actually use the collider in the simulation.
            *
            * @param index index of collider to update
            * @param colliderGdp detail for the emitter geo. Usually from
            * inputGeo()
            *
            * @return bool
         */
        bool updateCollider (const uint index, const GU_Detail *colliderGdp=0);

        /**
            * @brief Update collider data, cooking colliders at certain
            * contexts. 
            *
            * Analise collider geometry and update data structures.
            * This is needed to actually use the collider in the simulation.
            * This version of the function allows to update details at certain
            * contexts/times.
            * At the moment only polygons colliders requires loading details at
            * start and end of current sampling.
            * Geometry update will only be done if field is time dependent and
            * if sample is greater than 0, field needs to be set as accurate.
            *
            * @param index index of collider to update
            * @param start frame time context
            * @param end frame end time context
            * @param sample sample substep number.  Optional only used for
            * accurate colliders
            * @param start_cur current sample start time context. Optional only used for
            * accurate colliders
            * @param end_cur current sample end time context. Optional only used for
            * accurate colliders
            * @param aux_cur current sample aux time context. Optional only used for
            * accurate colliders. For polygons, usually sample between
            * start-end.
            *
            * @return bool
         */
        bool updateCollider ( const uint index, const OP_Context &start, const OP_Context &end,
                const uint sample=0, const OP_Context *start_cur=0, 
                const OP_Context *end_cur=0, const OP_Context *aux_cur=0 );


        /**
            * @brief Add fields to the simulation 
            *
            * Go trough all possible fields and initiate data structures.
            *
            * @param context to current sample
            *
            * @return bool
         */
        bool addFields (OP_Context &context);

        /**
            * @brief Update all fields data for current sample time 
            *
            * @param start frame time context
            * @param end frame end time context
            * @param sample sample substep number.  Optional only used for
            * accurate fields
            * @param start_cur current sample start time context. Optional only used for
            * accurate fields
            * @param end_cur current sample end time context. Optional only used for
            * accurate fields
            * @param prev_cur current sample previous time context. Optional only used for
            * accurate fields
            *
            * @return bool
         */
        bool updateFields (const OP_Context &start, const OP_Context &end, 
                const uint sample=0, const OP_Context *start_cur=0, 
                const OP_Context *end_cur=0, const OP_Context *prev_cur=0);

        /**
            * @brief Update field data, cooking fields at certain
            * contexts. 
            *
            * Analise field geometry and update data structures.
            * This is needed to actually use the field in the simulation.
            * This version of the function allows to update details at certain
            * contexts/times.
            * At the moment only polygons fields requires loading details at
            * start and end of current sampling.
            * Geometry update will only be done if field is time dependent and
            * if sample is greater than 0, field needs to be set as accurate.
            *
            * @param index index of collider to update
            * @param start frame time context
            * @param end frame end time context
            * @param sample sample substep number.  Optional only used for
            * accurate fields
            * @param start_cur current sample start time context. Optional only used for
            * accurate fields
            * @param end_cur current sample end time context. Optional only used for
            * accurate fields
            * @param prev_cur current sample previous time context. Optional only used for
            * accurate fields
            *
            * @return bool
         */
        bool updateField ( const uint index, const OP_Context &start, const OP_Context &end,
                const uint sample=0, const OP_Context *start_cur=0, 
                const OP_Context *end_cur=0, const OP_Context *prev_cur=0 );

        /**
            * @brief Update field data 
            *
            * Analise field geometry and update data structures.
            * This is needed to actually use the field in the simulation.
            *
            * @param index index of field to update
            * @param fieldGdp detail for the field geo. Usually from
            * inputGeo()
            *
            * @return bool
         */
        bool updateField (const uint index, const GU_Detail *fieldGdp=0);

        /**
            * @brief Release emitters resources for sample
            *
            * Release all resources for emitters not needed for next samples
            *
            * @param sample current frame sample ( subsample )
            * @param force force release time non dependent resources
            *
            * @return bool
         */
        bool releaseEmitters ( const unsigned sample=0, const bool force=false );


        /**
            * @brief Release colliders resources for sample
            *
            * Release all resources for colliders not needed for next samples
            *
            * @param sample current frame sample ( subsample )
            * @param force force release time non dependent resources
            *
            * @return bool
         */
        bool releaseColliders ( const unsigned sample=0, const bool force=false );

        /**
            * @brief Whether or not multithread should be used
            *
            * @return bool
         */


        /**
            * @brief Add terrain to the simulation 
            *
            * Setup terrain geometry for the simulation
            *
            * @param context to current sample
            *
            * @return bool
         */
        bool addTerrain (OP_Context &context);

        /**
            * @brief Update terrain collider data.
            *
            * Update terrain geometry and update data structures.
            * Geometry update will only be done if field is time dependent and
            * if sample is greater than 0, field needs to be set as accurate.
            *
            * @param start frame time context
            * @param end frame end time context
            *
            * @return bool
         */
        bool updateTerrain ( const OP_Context &start, const OP_Context &end );


        bool shouldMultiThread();


        /**
            * @brief Process particle 
            *
            * Process particle for current time sample
            *
            * @param ptOffset particle offset
            * @param info info object to manage multithreading
            *
            *
            * @return bool
         */
        bool processParticle(const GA_Offset ptOffset, const UT_JobInfo *info=0);

        THREADED_METHOD(               // Construct three parameter threaded method
                SOP_YAPS,            // Name of class
                shouldMultiThread(), // Evaluated to see if we should multithread.
                processParticles                   // Name of function
                );
        void processParticlesSingleThread();
        void processParticlesPartial(const UT_JobInfo &info);
        

        /**
            * @brief Set a preview color for the particle 
            *
            * Using settings for preview color, set it according for current
            * particle.
            *
            * @param ptOffset offset for current particle
            * @param properties particle properties struct
            *
            * @return void
         */
        void setParticlePrevClr (const GA_Offset ptOffset, const ParticleProperties &properties);

        /**
            * @brief update field parameters 
            *
            * Depending of the type of field, update interenal varaibles from UI
            * parameters.
            * Some non animatable parameters are only updated when the field is
            * created using the iscreated flag.
            *
            * @param field Field to update
            * @param i is the collider or field index in the list
            * @param iscollider whether or not the field is in the colliders
            * list
            * @param iscreated whether or not the field is being just created
            *
            * @return bool
         */
        bool updateFieldParms (Field *field, int i, bool iscollider=false, bool iscreated=false);

        /**
            * @brief Callback for node input connections
            *
            * Function called every time a connection changes
            *
            * @param which which connection has changed
            *
            * @return void
         */
        /*
        virtual void inputConnectChanged( int which_input )
        {
            std::cout << "Input " << which_input << " changed" << std::endl;
        }
        */


};

#endif
