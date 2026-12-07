using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectiveFaceMergeTests
{
    private const double Tolerance = 1e-6;
    private static readonly ParameterInterval Unit = new(0, 1);

    [Test]
    public async Task Should_merge_certified_retimed_freeform_sheets_with_the_native_area()
    {
        var native = await SolidCoreReference.ReadObservations("coincident_surface_cover",
            "TEDTOOLKIT_COINCIDENT_SURFACE_COVER_REFERENCE");
        var first = Sheet(ProjectiveSurfaceCoverTests.Graph(0, 1));
        var second = Sheet(ProjectiveSurfaceCoverTests.Graph(1, 2, projective: true, rateV: 1));
        var sewn = BrepStitcher.IntoShell([first, second], Tolerance).Body;
        var shared = SharedEdges(sewn).Single();
        await Assert.That(sewn.Faces.Length).IsEqualTo((int)native["projective-sheet-sewn"][0]);
        await Assert.That(sewn.Edges.Length).IsEqualTo((int)native["projective-sheet-sewn"][1]);
        var record = BrepConverter.ToRecordWithRadialUses(sewn);
        var result = await ReadCertified(BrepOperations.MergeFaces(record));
        await Assert.That(native["projective-sheet-merged"][0]).IsEqualTo(2d);
        await Assert.That(result.Faces.Length).IsEqualTo(1);
        await Assert.That(result.GetSurfaceArea(relativeTolerance: 1e-8))
            .IsEqualTo(native["projective-sheet-merged"][3]).Within(1e-7);
        await Assert.That(SharedEdges(result).Any()).IsFalse();
        await Assert.That(result.GetFace(new(0)).NurbsForm.ActiveSurfaceBounds.Max.X).IsEqualTo(2).Within(1e-12);
        var retained = await ReadCertified(BrepOperations.MergeFaces(record, [shared]));
        await Assert.That(retained.Faces.Length).IsEqualTo((int)native["projective-sheet-retained"][0]);
        await Assert.That(retained.Edges.Length).IsEqualTo((int)native["projective-sheet-retained"][1]);
        await Assert.That(SharedEdges(retained).Count()).IsEqualTo(1);
    }

    [Test]
    public async Task Should_keep_an_oblique_multispan_hole_in_the_covering_chart()
    {
        var first = Sheet(ProjectiveSurfaceCoverTests.Graph(0, 1));
        var second = AddObliqueHole(Sheet(ProjectiveSurfaceCoverTests.Graph(1, 2, projective: true, rateV: 1)));
        var sewn = BrepStitcher.IntoShell([first, second], Tolerance).Body;
        var area = sewn.GetSurfaceArea(relativeTolerance: 1e-8);
        var result = await ReadCertified(BrepOperations.MergeFaces(BrepConverter.ToRecordWithRadialUses(sewn)));
        await Assert.That(result.Faces.Length).IsEqualTo(1);
        await Assert.That(result.GetFace(new(0)).Loops.Length).IsEqualTo(2);
        await Assert.That(result.GetFaceLoopUvOrientation(new(0), new(1))).IsEqualTo(BrepLoopOrientation.Clockwise);
        await Assert.That(result.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(area).Within(2e-7);

        var hole = result.GetLoop(result.GetFace(new(0)).Loops[1]);
        var diagonal = hole.GetTrim(1).ParameterCurve;
        var at = diagonal.Evaluate(.5);
        await Assert.That(at.OffsetFrom(new(5d / 3, .375, 0)).Length).IsLessThan(1e-11);
        await Assert.That(((BSplineCurve)diagonal).Knots.Contains(.5)).IsTrue();
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    public async Task Should_replace_the_old_shared_edge_with_the_periodic_seam(bool transpose, bool refine)
    {
        var cylinder = new CylinderFaceLabel(Frame3d.Identity, 2);
        var full = SurfaceSplineForm.Create(cylinder, new(0, .5, Math.Tau, 1.5)).Spline;
        var band = new Bounds2d(2, .5, 3, 1.5);
        var patch = ProjectiveSurfaceCoverTests.WrappedPatch();
        if (refine)
            patch = patch.InsertKnotU(.125);
        if (transpose)
        {
            full = full.SwapUV();
            patch = patch.SwapUV();
            band = band.Transpose();
        }
        var first = Sheet(full, band);
        var cover = full.CoverCoincidentSurface(patch, Tolerance);
        await Assert.That(cover.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        await Assert.That(cover.CrossedSeams).IsEqualTo(transpose ? SurfaceSeamDirections.V : SurfaceSeamDirections.U);
        var second = Sheet(patch);
        var sewn = BrepStitcher.IntoShell([first, second], Tolerance).Body;
        var shared = sewn.GetEdge(SharedEdges(sewn).Single());
        await Assert.That(shared.Curve.Evaluate(shared.Interval.Midpoint).Y).IsEqualTo(-2).Within(1e-9);
        var result = await ReadCertified(BrepOperations.MergeFaces(BrepConverter.ToRecordWithRadialUses(sewn)));
        await Assert.That(result.Faces.Length).IsEqualTo(2);
        var id = SharedEdges(result).Single();
        var seam = result.GetEdge(id);
        await Assert.That(seam.Curve.Evaluate(seam.Interval.Midpoint).X).IsEqualTo(2).Within(1e-9);
        await Assert.That(result.GetEdgeLength(id)).IsEqualTo(1).Within(1e-9);
        await Assert.That(result.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(3 * Math.PI).Within(2e-7);
    }

    [Test]
    public async Task Should_leave_both_faces_when_a_retimed_boundary_fails_the_lift_check()
    {
        var first = Sheet(ProjectiveSurfaceCoverTests.Graph(0, 1));
        var second = Sheet(ProjectiveSurfaceCoverTests.Graph(1, 2, projective: true, rateV: 1));
        var loop = second.Loops[0];
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        trims[0] = trims[0] with
        {
            ParameterCurve = new BSplineCurve(2, [new(0, 0, 0), new(.5, .02, 0), new(1, 0, 0)], [0, 0, 0, 1, 1, 1]),
        };
        second = new Brep(second.Vertices.ToArray(), second.Edges.ToArray(), [new(trims)], second.Faces.ToArray(),
            second.Shells.ToArray(), second.Regions.ToArray(), Tolerance);
        var sewn = BrepStitcher.IntoShell([first, second], Tolerance).Body;
        var result = BrepConverter.ToKernel(BrepOperations.MergeFaces(BrepConverter.ToRecordWithRadialUses(sewn)));
        await Assert.That(result.Faces.Length).IsEqualTo(2);
        await Assert.That(SharedEdges(result).Count()).IsEqualTo(1);
    }

    [Test]
    public async Task Should_merge_and_validate_trims_after_rounding_a_period_endpoint()
    {
        var cylinder = new CylinderFaceLabel(Frame3d.Identity, 2);
        var full = SurfaceSplineForm.Create(cylinder, new(0, .5, Math.Tau, 1.5)).Spline;
        var first = Sheet(full, new Bounds2d(3, .5, 3.3, 1.5));
        var patch = PeriodicSurfaceCoverTests.LiftedCylinder().Extract(new(-.7, .5, .4, 1.5));
        var cover = full.CoverCoincidentSurface(patch, Tolerance);
        await Assert.That(cover.Status).IsEqualTo(CoincidentSurfaceCoverStatus.Covered);
        await Assert.That(cover.HasRoundedPeriodEndpoints).IsTrue();
        var sewn = BrepStitcher.IntoShell([first, Sheet(patch)], Tolerance).Body;
        await Assert.That(SharedEdges(sewn).Count()).IsEqualTo(1);
        var merged = BrepOperations.MergeFaces(BrepConverter.ToRecordWithRadialUses(sewn));
        merged.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(merged, validateTopology: true);
        var seam = result.GetEdge(SharedEdges(result).Single());
        await Assert.That(seam.Curve.Evaluate(seam.Interval.Midpoint).X).IsEqualTo(2).Within(1e-9);
        await Assert.That(result.CertifyTrimmedSurfaceLifts(Tolerance, default)).IsTrue();
        await Assert.That(result.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(sewn.GetSurfaceArea(relativeTolerance: 1e-8)).Within(2e-7);
    }

    private static async Task<Brep> ReadCertified(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CertifyTrimmedSurfaceLifts(Tolerance, default)).IsTrue();
        return result;
    }

    private static IEnumerable<BrepEdgeId> SharedEdges(Brep body) => Enumerable.Range(0, body.Edges.Length)
        .Select(i => new BrepEdgeId(i)).Where(edge => body.GetRadialEdgeUses(edge).Length == 2);

    private static Brep Sheet(BSplineSurface support, Bounds2d? modeled = null)
    {
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(modeled is { } region ? support.Extract(region) : support, null);
        var edges = sheet.Edges.ToArray().Select(e => e with { Curve = ((BSplineCurve)e.Curve).Reparameterize(Unit), Interval = Unit }).ToArray();
        var loop = sheet.Loops[0];
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim)
            .Select(t => t with { ParameterCurve = ((BSplineCurve)t.ParameterCurve).Reparameterize(Unit) }).ToArray();
        return new(sheet.Vertices.ToArray(), edges, [new(trims)], [new(support, [new(0)], false, modeledDomain: modeled)],
            sheet.Shells.ToArray(), sheet.Regions.ToArray(), Tolerance);
    }

    private static Brep AddObliqueHole(Brep sheet)
    {
        Point2d[] corners = [new(.25, .25), new(.25, .625), new(.625, .25)];
        var vertices = sheet.Vertices.ToArray().ToList();
        var edges = sheet.Edges.ToArray().ToList();
        var support = sheet.Faces[0].Surface;
        var first = vertices.Count;
        vertices.AddRange(corners.Select(p => new BrepVertex(support.Evaluate(p.X, p.Y))));
        var trims = new BrepEdgeUse[corners.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            var j = (i + 1) % corners.Length;
            var (a, b) = (corners[i], corners[j]);
            var weight = i == 1 ? 2d : 1d;
            var uv = new BSplineCurve(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], [0, 0, 1, 1], [1, weight]);
            if (i == 1)
                uv = uv.InsertKnot(.5);
            trims[i] = new(new(edges.Count), false, uv);
            edges.Add(new(LiftGraphLine(a, b, weight), Unit, new(first + i), new(first + j)));
        }
        return new(vertices.ToArray(), edges.ToArray(), [sheet.Loops[0], new(trims)],
            [new(support, [new(0), new(1)])], sheet.Shells.ToArray(), sheet.Regions.ToArray(), Tolerance);
    }

    private static BSplineCurve LiftGraphLine(Point2d a, Point2d b, double weight)
    {
        double[] y = [a.Y, b.Y * weight];
        double[] yDivisor = [1, weight];
        double[] xNumerator = [1 + 3 * a.X, (1 + 3 * b.X) * weight];
        double[] xDivisor = [1 + a.X, (1 + b.X) * weight];
        var baseWeight = BernsteinPolynomial.Multiply(xDivisor, xDivisor);
        var weights = BernsteinPolynomial.Multiply(baseWeight, yDivisor);
        var x = BernsteinPolynomial.Multiply(BernsteinPolynomial.Multiply(xNumerator, xDivisor), yDivisor);
        var z = BernsteinPolynomial.Multiply(BernsteinPolynomial.Multiply(xNumerator, xNumerator), yDivisor);
        var linearTerm = BernsteinPolynomial.Multiply(BernsteinPolynomial.Multiply(
            [xNumerator[0] + xDivisor[0], xNumerator[1] + xDivisor[1]], xDivisor), y);
        var yNumerator = BernsteinPolynomial.Multiply(y, baseWeight);
        var points = Enumerable.Range(0, 4).Select(i =>
            new Point3d(x[i] / weights[i], yNumerator[i] / weights[i], (z[i] + .2 * linearTerm[i]) / weights[i])).ToArray();
        return new(3, points, [0, 0, 0, 0, 1, 1, 1, 1], weights);
    }
}
