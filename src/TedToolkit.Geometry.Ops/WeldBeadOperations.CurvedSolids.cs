using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class WeldBeadOperations
{
    /// <summary>Constructs a portable detached weld solid with square ends along one open curved span.</summary>
    /// <param name="joint">The spatial joint curve.</param>
    /// <param name="span">The weld's interval within the joint's parameter domain.</param>
    /// <param name="firstSupport">The support receiving the first leg.</param>
    /// <param name="secondSupport">The support receiving the second leg.</param>
    /// <param name="firstLeg">The first toe's distance from the root.</param>
    /// <param name="secondLeg">The second toe's distance from the root.</param>
    /// <param name="sagitta">The signed arc height above the transverse chord.</param>
    /// <param name="tolerance">The positive model-space trim and stitch tolerance.</param>
    /// <param name="body">The portable solid on success.</param>
    /// <param name="failure">The conversion, station or solid construction stage that failed.</param>
    /// <returns>True when the fitted weld closes into a manifold solid.</returns>
    public static bool TryBuildSquareEndedSolid(CurveRecord joint, ParameterInterval span, WeldBeadSupportRecord firstSupport,
        WeldBeadSupportRecord secondSupport, double firstLeg, double secondLeg, double sagitta, double tolerance,
        [NotNullWhen(true)] out BrepRecord? body, out WeldBeadStationFailure failure) =>
        TryBuildCurvedSolid(joint, span, firstSupport, secondSupport, firstLeg, secondLeg, sagitta, WeldBeadEnd.Square,
            WeldBeadEnd.Square, tolerance, out body, out failure);

    /// <summary>Constructs a portable detached weld solid with square, tapered or rounded ends.</summary>
    /// <param name="joint">The spatial joint curve.</param>
    /// <param name="span">The weld's interval within the joint's parameter domain.</param>
    /// <param name="firstSupport">The support receiving the first leg.</param>
    /// <param name="secondSupport">The support receiving the second leg.</param>
    /// <param name="firstLeg">The first toe's distance at the whole section.</param>
    /// <param name="secondLeg">The second toe's distance at the whole section.</param>
    /// <param name="sagitta">The signed arc height of the whole section.</param>
    /// <param name="startShape">The shape at the smaller leader parameter.</param>
    /// <param name="endShape">The shape at the larger leader parameter.</param>
    /// <param name="tolerance">The positive model-space trim and stitch tolerance.</param>
    /// <param name="body">The portable solid on success.</param>
    /// <param name="failure">The conversion, station or solid construction stage that failed.</param>
    /// <returns>True when the fitted weld closes into a manifold solid.</returns>
    public static bool TryBuildCurvedSolid(CurveRecord joint, ParameterInterval span, WeldBeadSupportRecord firstSupport,
        WeldBeadSupportRecord secondSupport, double firstLeg, double secondLeg, double sagitta, WeldBeadEnd startShape,
        WeldBeadEnd endShape, double tolerance, [NotNullWhen(true)] out BrepRecord? body, out WeldBeadStationFailure failure)
    {
        body = null;
        failure = new(WeldBeadStationRefusal.Leader);
        if (!TryReadJoint(joint, span, out var curve))
            return false;
        failure = new(WeldBeadStationRefusal.FirstSupport);
        if (!TryReadSupport(firstSupport, out var first))
            return false;
        failure = new(WeldBeadStationRefusal.SecondSupport);
        if (!TryReadSupport(secondSupport, out var second))
            return false;
        var evaluator = new WeldBeadStationEvaluator(curve, first, second);
        if (!evaluator.TryBuildSolid(span, firstLeg, secondLeg, sagitta, startShape, endShape, tolerance, out var solid, out failure))
            return false;
        body = BrepConverter.ToRecord(solid);
        return true;
    }

    private static bool TryReadJoint(CurveRecord record, ParameterInterval span, [NotNullWhen(true)] out ICurve3d? joint)
    {
        joint = null;
        try
        {
            if (record is CircleRecord circle)
            {
                if (!CurveConverter.TryToCircularArc(circle, span.Min, span.Max, out var arc))
                    return false;
                joint = arc;
            }
            else
            {
                joint = CurveConverter.ToKernel(record);
            }
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadSupport(WeldBeadSupportRecord record, [NotNullWhen(true)] out WeldBeadFootSolver? solver)
    {
        solver = null;
        if (record?.Surface is not (PlanarSurfaceRecord or CylinderSurfaceRecord or SplineSurfaceRecord))
            return false;
        try
        {
            solver = new(SurfaceConverter.ToKernel(record.Surface), record.ReverseSide);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }
}
