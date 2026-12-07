using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Finds control correspondences between whole-box spline faces of the portable body.</summary>
    /// <param name="body">The body whose shared edges are inspected.</param>
    /// <returns>The identified shared edges and their correspondence or incompatibility.</returns>
    public static BrepControlSeam[] GetControlSeams(BrepRecord body) => BrepConverter.ToKernel(body).GetControlSeams();

    /// <summary>Copies a face as a standalone spline sheet with an editable control net.</summary>
    /// <param name="body">The portable body.</param>
    /// <param name="face">The face to prepare for editing.</param>
    /// <returns>A portable sheet exposing both sides of the editable spline.</returns>
    public static BrepRecord CreateEditableControlSheet(BrepRecord body, BrepFaceId face) =>
        BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(body).CreateEditableControlSheet(face));

    /// <summary>Reads the editable control surface of a one-face B-rep.</summary>
    /// <param name="sheet">The portable B-rep with one supported face.</param>
    /// <returns>The portable spline control net in the editable chart.</returns>
    /// <exception cref="NotSupportedException">The B-rep is outside the supported one-face spline scope.</exception>
    public static SplineSurfaceRecord GetSplineSheetControlSurface(BrepRecord sheet) =>
        (SplineSurfaceRecord)SurfaceConverter.ToRecord(ReadEditableControlSheet(sheet).GetSplineSheetControlSurface());

    /// <summary>Sets positions in a spline sheet's control net, including its tied points.</summary>
    /// <param name="sheet">The portable B-rep with one supported face.</param>
    /// <param name="moves">Replacements in application order, with the last move of a tied group taking precedence.</param>
    /// <returns>The edited standalone sheet with rebuilt spatial edges and UV trims.</returns>
    public static BrepRecord SetSplineSheetControlPoints(BrepRecord sheet, ReadOnlySpan<SurfaceControlPointMove> moves)
    {
        SurfaceOperations.CheckControlPointMoves(moves);
        var body = ReadEditableControlSheet(sheet);
        var edited = body.GetSplineSheetControlSurface().WithControlPointMoves(moves, body.Tolerance);
        return BrepConverter.ToRecordWithRadialUses(body.WithSplineSheetControlSurface(edited));
    }

    /// <summary>Displaces selected controls in a spline sheet using the requested falloff and ties.</summary>
    /// <param name="sheet">The portable B-rep with one supported face.</param>
    /// <param name="selected">The selected control indices.</param>
    /// <param name="displacement">The displacement of a fully selected control.</param>
    /// <param name="falloff">The influence of the selection on nearby indices.</param>
    /// <returns>The edited standalone sheet with rebuilt spatial edges and UV trims.</returns>
    public static BrepRecord MoveSplineSheetControlPoints(BrepRecord sheet, ReadOnlySpan<SurfaceControlPointIndex> selected,
        Vector3d displacement, SurfaceControlFalloff falloff = default)
    {
        var body = ReadEditableControlSheet(sheet);
        var surface = body.GetSplineSheetControlSurface();
        SurfaceOperations.CheckControlSelection(surface.ControlPoints.Length, displacement);
        return WriteDisplacedSheet(body, surface.MoveControlPoints(selected, displacement, falloff, body.Tolerance));
    }

    /// <summary>Displaces selected control lines in a spline sheet using the requested falloff and ties.</summary>
    /// <param name="sheet">The portable B-rep with one supported face.</param>
    /// <param name="fixedAxis">U selects rows and V selects columns.</param>
    /// <param name="selected">The selected line indices.</param>
    /// <param name="displacement">The displacement of a fully selected line.</param>
    /// <param name="falloff">The influence across neighboring lines.</param>
    /// <returns>The edited standalone sheet with rebuilt spatial edges and UV trims.</returns>
    public static BrepRecord MoveSplineSheetControlLines(BrepRecord sheet, SurfaceParameterAxis fixedAxis, ReadOnlySpan<int> selected,
        Vector3d displacement, SurfaceControlFalloff falloff = default)
    {
        var body = ReadEditableControlSheet(sheet);
        var surface = body.GetSplineSheetControlSurface();
        SurfaceOperations.CheckControlSelection(surface.ControlPoints.Length, displacement);
        return WriteDisplacedSheet(body, surface.MoveControlLines(fixedAxis, selected, displacement, falloff, body.Tolerance));
    }

    /// <summary>Refits an editable polynomial sheet in a uniform spline space on the unit square.</summary>
    /// <param name="sheet">The portable B-rep with one editable face.</param>
    /// <param name="degreeU">The target U degree.</param>
    /// <param name="degreeV">The target V degree.</param>
    /// <param name="spansU">The positive number of U knot spans.</param>
    /// <param name="spansV">The positive number of V knot spans.</param>
    /// <param name="maximumDeviation">The finite nonnegative upper limit in model units.</param>
    /// <param name="cancellationToken">Cancels sampling, fitting, and deviation certification.</param>
    /// <returns>The portable refitted sheet when the bound meets the requested limit, and the computed bound.</returns>
    public static (BrepRecord? Sheet, double DeviationBound) RebuildSplineSheet(BrepRecord sheet, int degreeU, int degreeV,
        int spansU, int spansV, double maximumDeviation, CancellationToken cancellationToken = default)
    {
        var (fit, bound) = BrepConverter.ToKernel(sheet).RebuildSplineSheet(degreeU, degreeV, spansU, spansV, maximumDeviation, cancellationToken);
        return (fit is null ? null : BrepConverter.ToRecordWithRadialUses(fit), bound);
    }

    private static BrepRecord WriteDisplacedSheet(Brep body, BSplineSurface surface)
    {
        SurfaceOperations.CheckDisplacedSurface(surface);
        return BrepConverter.ToRecordWithRadialUses(body.WithSplineSheetControlSurface(surface));
    }

    private static Brep ReadEditableControlSheet(BrepRecord sheet)
    {
        var body = BrepConverter.ToKernel(sheet);
        if (body.Faces.Length != 1)
            throw new NotSupportedException("A control sheet operation requires one face.");
        return body.CreateEditableControlSheet(new(0));
    }
}
