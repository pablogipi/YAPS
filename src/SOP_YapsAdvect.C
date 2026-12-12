/*
 * YAPS — Yet Another Particle Solver
 * SOP_YapsAdvect: integrate forces/drag, advect, collide against a level-set VDB.
 *
 * Inputs:
 *   0: particles (P, v, optional force/mass/pscale/targetv/airresist/stopped)
 *   1: optional collider geometry containing a level-set VDB
 *
 * Designed to run in place inside a compile block within a Solver SOP.
 */

#include "SOP_YapsAdvect.proto.h"

#include <GU/GU_Detail.h>
#include <GEO/GEO_PrimVDB.h>
#include <GA/GA_Handle.h>
#include <GA/GA_Iterator.h>
#include <GA/GA_SplittableRange.h>
#include <GA/GA_PrimitiveTypes.h>
#include <OP/OP_Operator.h>
#include <OP/OP_OperatorTable.h>
#include <PRM/PRM_TemplateBuilder.h>
#include <SOP/SOP_Node.h>
#include <SOP/SOP_NodeVerb.h>
#include <SYS/SYS_Math.h>
#include <UT/UT_DSOVersion.h>
#include <UT/UT_ParallelUtil.h>
#include <UT/UT_StringHolder.h>

#include <openvdb/openvdb.h>
#include <openvdb/tools/Interpolation.h>

#include <optional>

using namespace UT::Literal;

namespace {

// ---------------------------------------------------------------------------
// Parameters (compiled into SOP_YapsAdvect.proto.h by houdini_generate_proto_headers)
// ---------------------------------------------------------------------------
const char *theDsFile = R"THEDSFILE(
{
    name    parameters
    parm {
        name    "timestep"
        label   "Time Step"
        type    float
        default { "0.0416667" }
        range   { 0! 0.1 }
        help    "Substep size. The HDA should drive this from 1/$FPS/substeps."
    }
    parm {
        name    "collide"
        label   "Collide"
        type    toggle
        default { "1" }
    }
    parm {
        name    "radius"
        label   "Default Radius"
        type    float
        default { "0.01" }
        range   { 0! 1 }
        disablewhen "{ collide == 0 }"
        help    "Collision radius when the points have no pscale attribute."
    }
    parm {
        name    "bounce"
        label   "Bounce"
        type    float
        default { "0.2" }
        range   { 0! 1! }
        disablewhen "{ collide == 0 }"
    }
    parm {
        name    "friction"
        label   "Friction"
        type    float
        default { "0.1" }
        range   { 0! 1! }
        disablewhen "{ collide == 0 }"
    }
}
)THEDSFILE";

const UT_StringHolder theSOPTypeName("yaps_advect"_sh);

using SDFSampler = openvdb::tools::GridSampler<openvdb::FloatGrid::ConstAccessor,
                                               openvdb::tools::BoxSampler>;

// Push a point out of the SDF and resolve its velocity (bounce + Coulomb-ish friction).
inline void
collideSDF(const SDFSampler &s, double h, float radius, float bounce, float friction,
           UT_Vector3F &P, UT_Vector3F &v)
{
    using openvdb::Vec3d;
    const Vec3d p(P.x(), P.y(), P.z());
    const float phi = s.wsSample(p);
    if (phi >= radius)
        return;

    Vec3d n(s.wsSample(p + Vec3d(h, 0, 0)) - s.wsSample(p - Vec3d(h, 0, 0)),
            s.wsSample(p + Vec3d(0, h, 0)) - s.wsSample(p - Vec3d(0, h, 0)),
            s.wsSample(p + Vec3d(0, 0, h)) - s.wsSample(p - Vec3d(0, 0, h)));
    const double len = n.length();
    if (len < 1e-12)
        return;
    n /= len;

    const UT_Vector3F N(float(n.x()), float(n.y()), float(n.z()));
    P += N * (radius - phi);

    const float vn = v.dot(N);
    if (vn < 0.f)
    {
        const UT_Vector3F vN = N * vn;
        const UT_Vector3F vT = v - vN;
        v = vT * SYSmax(0.f, 1.f - friction) - vN * bounce;
    }
}

const openvdb::FloatGrid::ConstPtr
findLevelSet(const GU_Detail *gdp)
{
    if (!gdp)
        return nullptr;
    for (GA_Iterator it(gdp->getPrimitiveRange()); !it.atEnd(); ++it)
    {
        const GEO_Primitive *prim = gdp->getGEOPrimitive(*it);
        if (prim->getTypeId() != GA_PRIMVDB)
            continue;
        auto vdb = static_cast<const GEO_PrimVDB *>(prim);
        auto grid = openvdb::gridConstPtrCast<openvdb::FloatGrid>(vdb->getConstGridPtr());
        if (grid && grid->getGridClass() == openvdb::GRID_LEVEL_SET)
            return grid;
    }
    return nullptr;
}

} // namespace

// ---------------------------------------------------------------------------
// Verb
// ---------------------------------------------------------------------------
class SOP_YapsAdvectVerb : public SOP_NodeVerb
{
public:
    SOP_NodeParms   *allocParms() const override { return new SOP_YapsAdvectParms(); }
    UT_StringHolder  name() const override { return theSOPTypeName; }
    CookMode         cookMode(const SOP_NodeParms *) const override { return COOK_INPLACE; }
    void             cook(const CookParms &cookparms) const override;

    static const SOP_NodeVerb::Register<SOP_YapsAdvectVerb> theVerb;
};

const SOP_NodeVerb::Register<SOP_YapsAdvectVerb> SOP_YapsAdvectVerb::theVerb;

void
SOP_YapsAdvectVerb::cook(const CookParms &cookparms) const
{
    auto &&parms = cookparms.parms<SOP_YapsAdvectParms>();
    GU_Detail *gdp = cookparms.gdh().gdpNC();

    const float dt = float(parms.getTimestep());
    if (dt <= 0.f)
        return;

    // Velocity is required; create it if missing.
    GA_RWHandleV3 vH(gdp->findPointAttribute("v"));
    if (!vH.isValid())
    {
        GA_Attribute *a = gdp->addFloatTuple(GA_ATTRIB_POINT, "v", 3);
        a->setTypeInfo(GA_TYPE_VECTOR);
        vH.bind(a);
    }
    GA_RWHandleV3 Ph(gdp->getP());
    GA_RWHandleV3 forceH(gdp->findPointAttribute("force"));

    GA_ROHandleF  massH    (gdp, GA_ATTRIB_POINT, "mass");
    GA_ROHandleF  pscaleH  (gdp, GA_ATTRIB_POINT, "pscale");
    GA_ROHandleF  airH     (gdp, GA_ATTRIB_POINT, "airresist");
    GA_ROHandleV3 targetvH (gdp, GA_ATTRIB_POINT, "targetv");
    GA_ROHandleI  stoppedH (gdp, GA_ATTRIB_POINT, "stopped");

    openvdb::FloatGrid::ConstPtr sdf;
    if (parms.getCollide())
    {
        sdf = findLevelSet(cookparms.inputGeo(1));
        if (!sdf && cookparms.inputGeo(1))
            cookparms.sopAddWarning(SOP_MESSAGE,
                "No level-set VDB found on the second input; collisions disabled.");
    }

    const float  defRadius = float(parms.getRadius());
    const float  bounce    = float(parms.getBounce());
    const float  friction  = float(parms.getFriction());
    const double h         = sdf ? sdf->voxelSize()[0] : 0.0;

    UTparallelFor(GA_SplittableRange(gdp->getPointRange()),
        [&](const GA_SplittableRange &r)
    {
        // One accessor/sampler per task: cached tree traversal, no sharing.
        std::optional<openvdb::FloatGrid::ConstAccessor> acc;
        std::optional<SDFSampler> sampler;
        if (sdf)
        {
            acc.emplace(sdf->getConstAccessor());
            sampler.emplace(*acc, sdf->transform());
        }

        GA_Offset start, end;
        for (GA_Iterator it(r); it.blockAdvance(start, end); )
        {
            for (GA_Offset pt = start; pt < end; ++pt)
            {
                if (stoppedH.isValid() && stoppedH.get(pt))
                    continue;

                UT_Vector3F v = vH.get(pt);
                const float mass = massH.isValid() ? SYSmax(massH.get(pt), 1e-6f) : 1.f;

                // Integrate and reset the force accumulator (POP convention).
                if (forceH.isValid())
                {
                    v += forceH.get(pt) * (dt / mass);
                    forceH.set(pt, UT_Vector3F(0, 0, 0));
                }

                // Exponential drag towards targetv (POP Drag / POP Wind convention).
                if (airH.isValid() && targetvH.isValid())
                {
                    const float k = 1.f - SYSexp(-airH.get(pt) * dt / mass);
                    v += (targetvH.get(pt) - v) * k;
                }

                UT_Vector3F P = Ph.get(pt) + v * dt;

                if (sampler)
                {
                    const float radius = pscaleH.isValid() ? pscaleH.get(pt) : defRadius;
                    collideSDF(*sampler, h, radius, bounce, friction, P, v);
                }

                Ph.set(pt, P);
                vH.set(pt, v);
            }
        }
    });

    Ph.bumpDataId();
    vH.bumpDataId();
    if (forceH.isValid())
        forceH.bumpDataId();
}

// ---------------------------------------------------------------------------
// Node
// ---------------------------------------------------------------------------
class SOP_YapsAdvect : public SOP_Node
{
public:
    static PRM_Template *buildTemplates()
    {
        static PRM_TemplateBuilder templ("SOP_YapsAdvect.C"_sh, theDsFile);
        return templ.templates();
    }

    static OP_Node *myConstructor(OP_Network *net, const char *name, OP_Operator *op)
    {
        return new SOP_YapsAdvect(net, name, op);
    }

    const SOP_NodeVerb *cookVerb() const override { return SOP_YapsAdvectVerb::theVerb.get(); }

    const char *inputLabel(OP_InputIdx idx) const override
    {
        return idx == 0 ? "Particles" : "Collider (level-set VDB)";
    }

protected:
    SOP_YapsAdvect(OP_Network *net, const char *name, OP_Operator *op)
        : SOP_Node(net, name, op)
    {
        mySopFlags.setManagesDataIDs(true);
    }

    OP_ERROR cookMySop(OP_Context &context) override
    {
        return cookMyselfAsVerb(context);
    }
};

void
newSopOperator(OP_OperatorTable *table)
{
    table->addOperator(new OP_Operator(
        theSOPTypeName,
        "YAPS Advect",
        SOP_YapsAdvect::myConstructor,
        SOP_YapsAdvect::buildTemplates(),
        1,      // min inputs
        2,      // max inputs
        nullptr,
        0));
}
