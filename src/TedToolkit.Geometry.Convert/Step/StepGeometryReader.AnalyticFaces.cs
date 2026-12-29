// Adapts face_domain and the analytic surface forms in SolidCore's solidcore-step/src/assembly.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private FaceRecord AppendAnalyticFace(ulong id, ISurface3d surface, StepFaceBounds bounds,
        bool reversed, StepFaceTopology topology, List<LoopRecord> loops, AnalyticFaceChart? chart)
    {
        var label = chart?.Label ?? AnalyticLabel(id, surface);
        var tolerance = GetFaceTolerance(id);
        if (bounds.Edges.Count == 0)
        {
            if (bounds.IsBoundlessRingTorus && label is TorusFaceLabel torus)
                return AppendTorusWithSeams(id, torus, bounds, reversed, topology, loops, tolerance);
            if (label is SphereFaceLabel sphere)
                return AppendWholeSphere(id, sphere, bounds.Vertices, reversed, tolerance, topology, loops);
            throw new StepGeometryException(id, "This surface requires an edge boundary.");
        }
        if (bounds.Edges.Count == 1 && bounds.Vertices.Count == 1 &&
            TryReadPole(label, bounds.Vertices[0], tolerance, out var pole) &&
            !topology.BoundaryContainsVertex(bounds.Edges[0], bounds.Vertices[0]))
            return AppendPoleCap(id, label, bounds.Edges[0], bounds.Vertices[0], pole, reversed, tolerance, topology, loops);
        if (!bounds.HasOuterEdge && bounds.Edges.Count > 1)
            throw new StepGeometryException(id, "A curved face with several bounds requires an explicit outer bound.");

        var uses = ToParameterUses(bounds.Edges);
        var domain = chart?.Domain ?? default;
        if (chart is null && !TryMeasureAnalyticFace(label, bounds, topology, tolerance, out domain))
            throw new StepGeometryException(id, "The boundary does not enclose a usable analytic parameter rectangle.");
        if (domain.Width > SurfaceSplineForm.MaximumSingleTurn && label is CylinderFaceLabel or ConeFaceLabel)
            return AppendWoundFace(id, label, domain, uses, bounds.Vertices, reversed, topology, loops, tolerance);
        var form = CreateAnalyticForm(id, label, domain, tolerance);
        return AppendAnalyticFaceBounds(id, form, null, uses, bounds.Vertices, reversed, topology, loops, tolerance);
    }

    private static bool TryMeasureAnalyticFace(IBrepFaceLabel label, StepFaceBounds bounds, StepFaceTopology topology,
        double tolerance, out Bounds2d domain, bool useFaceSide = false)
    {
        var uses = ToParameterUses(bounds.Edges);
        if (!SurfaceBoundaryExtent.TryMeasure(label, SpatialFaceUses(uses, topology), tolerance, out domain, useFaceSide))
            return false;
        if (label is SphereFaceLabel sphere && TryReadPolarHemisphere(sphere, bounds, topology, tolerance, out var half))
            domain = half;
        if (label is RevolutionFaceLabel { Revolution: { ProfilePeriod: { } period,
            Profile: BSplineCurve or HomogeneousBSplineCurve } revolution })
        {
            var measured = revolution.ProfileParameterFirst ? domain.U : domain.V;
            var active = revolution.ProfileDomain;
            // A collapsed end of a closed profile can project to either copy of its pole.
            // An entire measured period can use the exact clamped support at that seam.
            if ((!active.Contains(measured.Min) || !active.Contains(measured.Max)) &&
                measured.Length >= period * (1 - ConicSplineForm.TurnSlack))
                domain = revolution.ProfileParameterFirst ? new(active, domain.V) : new(domain.U, active);
        }
        return true;
    }

    private static IBrepFaceLabel AnalyticLabel(ulong id, ISurface3d surface) => surface switch
    {
        CylinderSurface3d cylinder => new CylinderFaceLabel(cylinder.Frame, cylinder.Radius),
        ConeSurface3d cone => new ConeFaceLabel(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
        SphereSurface3d sphere => new SphereFaceLabel(sphere.Frame, sphere.Radius),
        TorusSurface3d torus => new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
        PlacedRevolutionSurface3d revolution => new RevolutionFaceLabel(revolution),
        _ => throw new NotSupportedException($"STEP face #{id} has an unsupported surface for shell assembly."),
    };

    private static FaceRecord AppendAnalyticFaceBounds(ulong id, SurfaceSplineForm form, int? exterior,
        IReadOnlyList<ParameterLoopUse[]> edges, List<StepVertex> vertices, bool reversed, StepFaceTopology topology,
        List<LoopRecord> loops, double tolerance)
    {
        var indices = ImmutableArray.CreateBuilder<int>(edges.Count + vertices.Count + (exterior.HasValue ? 1 : 0));
        if (exterior is { } outer)
            indices.Add(outer);
        foreach (var boundary in edges)
        {
            if (!BrepConverter.TryRecoverFittedParameterLoop(form, topology.Edges, boundary, out var loop, tolerance))
                throw new StepGeometryException(id, "A boundary cannot be lifted onto the analytic spline form within tolerance.");
            indices.Add(loops.Count);
            loops.Add(JoinPoleTrims(form.Spline, loop, topology.Edges));
        }
        if (vertices.Count != 0)
        {
            ISurface3d vertexSupport = form.Label is ConeFaceLabel cone
                ? new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians)
                : form.Spline;
            AppendVertexLoops(vertexSupport, vertices, tolerance, topology, loops, indices);
        }
        return BrepConverter.CreateAnalyticFace(form, indices.MoveToImmutable(), reversed);
    }

    private static SurfaceSplineForm CreateAnalyticForm(ulong id, IBrepFaceLabel label, Bounds2d domain, double tolerance)
    {
        try
        {
            return SurfaceSplineForm.Create(label, domain, tolerance);
        }
        catch (ArgumentException exception)
        {
            throw new StepGeometryException(id, "The analytic surface cannot be formed over the measured rectangle.", exception);
        }
    }
}
