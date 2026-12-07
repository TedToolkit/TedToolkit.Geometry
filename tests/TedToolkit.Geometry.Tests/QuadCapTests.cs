using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class QuadCapTests
{
    [Test]
    [Arguments("square", false)]
    [Arguments("tangent", false)]
    [Arguments("planar-rim", true)]
    [Arguments("split-cylinder", false)]
    [Arguments("rounded", false)]
    [Arguments("rounded-split", false)]
    [Arguments("retained-rim", false)]
    public async Task Should_match_native_support_shape_controls_and_partials(string name, bool planarRim)
    {
        var native = await ReadNative();
        var sides = name switch
        {
            "square" => Square(),
            "tangent" => Tangent(0),
            "planar-rim" => PlanarFallback(),
            "split-cylinder" => SplitCylinder(),
            "retained-rim" => await RetainedRim(),
            _ => Rounded(name == "rounded-split"),
        };
        var source = sides.SelectMany(side => side.SelectMany(piece => piece.Curve.ControlPoints.ToArray())).ToArray();
        var support = FormFill.GetQuadCapSupport(sides[0], sides[1], sides[2], sides[3]);
        var constructed = TryConstruct(sides);
        await SplineSpaceTests.Match([support.Plane is null ? 1 : 2, constructed is null ? 0 : 1], native[name], name);
        await Assert.That(support.Plane is not null).IsEqualTo(planarRim);
        await Assert.That(constructed is null).IsEqualTo(planarRim);
        var cap = support.BoundaryReference;
        var countU = cap.KnotsU.Length - cap.DegreeU - 1;
        var countV = cap.KnotsV.Length - cap.DegreeV - 1;
        await SplineSpaceTests.Match([cap.DegreeU, cap.DegreeV, countU, countV, .. cap.KnotsU, .. cap.KnotsV],
            native[$"{name}-shape"], name);
        var controls = new List<double>();
        for (var v = 0; v < countV; v++)
        for (var u = 0; u < countU; u++)
        {
            var control = cap.ControlPoints[u * countV + v];
            controls.AddRange([control.Numerator.X, control.Numerator.Y, control.Numerator.Z, control.Weight]);
        }
        await SplineSpaceTests.Match(controls.ToArray(), native[$"{name}-controls"], name);
        var jets = new List<double>();
        foreach (var (u, v) in new[] { (0d, 0d), (.1875, .2), (.375, .5), (.77, .8), (1d, 1d) })
        {
            var (point, du, dv) = cap.EvaluateWithDerivatives(u, v);
            jets.AddRange([point.X, point.Y, point.Z, du.X, du.Y, du.Z, dv.X, dv.Y, dv.Z]);
            if (name == "split-cylinder")
            {
                var a = 1 - u;
                var term = 2 * Math.Sqrt(.5) * a * u;
                var w = a * a + term + u * u;
                await SplineSpaceTests.Match([point.X, point.Y, point.Z], [(a * a + term) / w, (term + u * u) / w, 2 * v],
                    "quarter cylinder");
            }
        }
        await SplineSpaceTests.Match(jets.ToArray(), native[$"{name}-jets"], name);
        await Assert.That(sides.SelectMany(side => side.SelectMany(piece => piece.Curve.ControlPoints.ToArray()))
            .SequenceEqual(source)).IsTrue();
        if (support.Plane is { } plane)
        {
            await Assert.That(Math.Abs(plane.Origin.Z) < 1e-14 && Math.Abs(plane.AxisU.Z) < 1e-14 &&
                Math.Abs(plane.AxisV.Z) < 1e-14).IsTrue();
        }
        if (name is "rounded" or "rounded-split")
            await SplineSpaceTests.Match([cap.Evaluate(.5, .5).Z], [3d / 256], "nonplanar center");
        if (name == "retained-rim")
            await Assert.That(cap.ControlPoints.ToArray().Any(point => point.Weight != 1)).IsTrue();
    }

    [Test]
    [Arguments("crossing")]
    [Arguments("missing-start")]
    [Arguments("incomplete")]
    [Arguments("nonunit-curve")]
    [Arguments("negative-weight")]
    [Arguments("out-of-order")]
    [Arguments("weight-closure")]
    [Arguments("within-side-degree")]
    [Arguments("opposite-side-degree")]
    public async Task Should_match_native_refusals_for_invalid_or_unprovable_rims(string name)
    {
        var native = await ReadNative();
        var sides = name == "crossing" ? Tangent(-Math.ScaleB(1, -40)) : InvalidSquare(name);
        var supported = true;
        try
        {
            _ = FormFill.GetQuadCapSupport(sides[0], sides[1], sides[2], sides[3]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            supported = false;
        }
        await SplineSpaceTests.Match([supported ? 1 : 0, TryConstruct(sides) is null ? 0 : 1], native[name], name);
        await Assert.That(supported).IsFalse();
    }

    [Test]
    public async Task Should_match_native_seam_orientation_and_corner_regularity_proofs()
    {
        var native = await ReadNative();
        double[] unit = [0, 0, 1, 1];
        double[] quadratic = [0, 0, 0, 1, 1, 1];
        double[] seam = [0, 0, .5, 1, 1];
        var collapsed = new HomogeneousBSplineSurface(1, 1,
            [H(0, 0), H(0, 0), H(1, 0), H(1, 1)], unit, unit);
        var reversing = new HomogeneousBSplineSurface(1, 1,
            [H(0, 0), H(0, 1), H(1, 0), H(1, 1), H(0, 0), H(0, 1)], seam, unit);
        var turn = new HomogeneousPoint3d[6];
        var e = Math.ScaleB(1, -40);
        for (var i = 0; i < 2; i++)
        for (var j = 0; j < 3; j++)
        {
            var u = (double)i;
            var v = j / 2d;
            var x = u + v;
            var y = u * v + (j == 2 ? 1 : 0) - e * v;
            var z = u + v + e * v;
            turn[3 * i + j] = H(2 * x + 3 * y + 6 * z, 3 * x - 6 * y + 2 * z, 6 * x + 2 * y - 3 * z);
        }
        var microscopicTurn = new HomogeneousBSplineSurface(1, 2, turn, unit, quadratic);
        var breaks = Enumerable.Range(0, 17).Select(i => i / 16d)
            .Concat(Enumerable.Range(0, 17).Select(i => 1 - (i / 16d) * (i / 16d))).Distinct().Order().ToArray();
        double[] knots = [0, .. breaks, 1];
        var manyCells = new HomogeneousBSplineSurface(1, 1,
            breaks.SelectMany(u => breaks.Select(v => H(u, v))).ToArray(), knots, knots);
        var tensors = new[] { collapsed, reversing, microscopicTurn, manyCells };
        var status = tensors.Select(tensor => FormFill.CertifyRegularity(tensor) ? 1d : 0).ToArray();
        await SplineSpaceTests.Match(status, native["regularity"], "native chart certificates");
        await Assert.That(status.SequenceEqual(new[] { 0d, 0d, 1d, 1d })).IsTrue();
        var portable = tensors.Select(tensor => FormFillOperations.CertifyRegularity(
            (HomogeneousSplineSurfaceRecord)SurfaceConverter.ToRecord(tensor)) ? 1d : 0).ToArray();
        await SplineSpaceTests.Match(portable, native["regularity"], "native portable chart certificates");
    }

    [Test]
    public async Task Should_match_regularity_refusals_for_invalid_portable_controls()
    {
        var native = await ReadNative();
        var record = new HomogeneousSplineSurfaceRecord(1, 1,
            [new(default, 0), new(default, 1), new(new(1, 0, 0), 1), new(new(1, 1, 0), 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await SplineSpaceTests.Match([Refused(record), Refused(record with { Controls = record.Controls.RemoveAt(0) })],
            native["regularity-record-refusals"], "invalid portable chart controls");

        static double Refused(HomogeneousSplineSurfaceRecord surface)
        {
            try { _ = FormFillOperations.CertifyRegularity(surface); }
            catch (ArgumentException) { return 1; }
            return 0;
        }
    }

    private static QuadCapPiece[][] Square() =>
        [[Piece([H(0, 0), H(1, 0)])], [Piece([H(1, 0), H(1, 1)])],
            [Piece([H(1, 1), H(0, 1)])], [Piece([H(0, 1), H(0, 0)])]];

    private static QuadCapPiece[][] InvalidSquare(string name)
    {
        var sides = Square();
        var first = sides[0][0];
        switch (name)
        {
            case "missing-start":
                sides[0][0] = first with { Start = .125 };
                break;
            case "incomplete":
                sides[0][0] = first with { End = .75 };
                break;
            case "nonunit-curve":
                sides[0][0] = new(0, 1, new(1, first.Curve.ControlPoints, [0, 0, 2, 2]));
                break;
            case "negative-weight":
                sides[0][0] = Piece([H(0, 0), H(1, 0, weight: -1)]);
                break;
            case "out-of-order":
                (sides[1], sides[3]) = (sides[3], sides[1]);
                break;
            case "weight-closure":
                sides[3][0] = Piece([H(0, 1), H(0, 0, weight: 2)]);
                break;
            case "within-side-degree":
                sides[0] = [new(0, .5, new(1, [H(0, 0), H(.25, 0), H(.5, 0)], [0, 0, .5, 1, 1])),
                    Piece([H(.5, 0), H(.75, 0), H(1, 0)], .5)];
                break;
            case "opposite-side-degree":
                sides[0] = [Piece([H(0, 0), H(.5, 0)], 0, .5), Piece([H(.5, 0), H(1, 0)], .5)];
                sides[2] = [Piece([H(1, 1), H(.5, 1), H(0, 1)])];
                break;
            default:
                throw new ArgumentOutOfRangeException(nameof(name));
        }
        return sides;
    }

    private static QuadCapPiece[][] Tangent(double h) =>
        [[Piece([H(0, 0), H(1, 0)])], [Piece([H(1, 0), H(1.5, .5), H(2, 2)])],
            [Piece([H(2, 2), H(1, 1)])], [Piece([H(1, 1), H(.5, h), H(0, 0)])]];

    private static QuadCapPiece[][] PlanarFallback()
    {
        var row = new[] { H(1, 0), H(1, .5), H(.5, 1.015625), H(0, 1) };
        var sides = new QuadCapPiece[4][];
        for (var i = 0; i < sides.Length; i++)
        {
            sides[i] = [Piece(row)];
            Rotate(row);
        }
        return sides;
    }

    private static QuadCapPiece[][] SplitCylinder()
    {
        var w = Math.Sqrt(.5);
        var arc = new[] { H(1, 0), H(w, w, weight: w), H(0, 1) };
        var baseSpace = SplineSpace.Polynomial(2, 0, 1);
        var splitSpace = new SplineSpace(2, [0, 0, 0, .375, .375, 1, 1, 1]);
        var split = baseSpace.Embed(arc, splitSpace);
        return [[Piece(Scaled(arc, 0, 7))], [Piece([H(0, 1), H(0, 1, 2d / 3), H(0, 1, 4d / 3), H(0, 1, 2)])],
            [Piece(Scaled(split[2..].Reverse(), 2, 3), 0, .625), Piece(Scaled(split[..3].Reverse(), 2, 11), .625)],
            [Piece([H(1, 0, 2), H(1, 0)])]];

        static HomogeneousPoint3d[] Scaled(IEnumerable<HomogeneousPoint3d> points, double z, double scale) =>
            points.Select(p => H(p.Numerator.X * scale, p.Numerator.Y * scale, (z * p.Weight) * scale, p.Weight * scale)).ToArray();
    }

    private static QuadCapPiece[][] Rounded(bool splitSides)
    {
        var cubic = SplineSpace.Polynomial(3, 0, 1);
        var quartic = SplineSpace.Polynomial(4, 0, 1);
        var half = new SplineSpace(4, [0, 0, 0, 0, 0, .5, .5, .5, .5, 1, 1, 1, 1, 1]);
        var row = cubic.Embed([H(-1, -1), H(-.75, -1.25), H(.75, -1.25), H(1, -1)], quartic);
        var sides = new QuadCapPiece[4][];
        for (var i = 0; i < sides.Length; i++)
        {
            var controls = (HomogeneousPoint3d[])row.Clone();
            if (i == 0)
                controls[2] = controls[2] with { Numerator = controls[2].Numerator with { Z = .0625 } };
            Rotate(row);
            if (splitSides)
            {
                var split = quartic.Embed(controls, half);
                sides[i] = [Piece(split.AsSpan(0, 5), 0, .5), Piece(split.AsSpan(4), .5)];
            }
            else
                sides[i] = [Piece(controls)];
        }
        return sides;
    }

    private static async Task<QuadCapPiece[][]> RetainedRim()
    {
        // Exact input from the pinned Rust regression for the 64 mm open refined Form rim.
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "quad_cap_rounded_rim.input.json");
        using var document = JsonDocument.Parse(await File.ReadAllTextAsync(path));
        return document.RootElement.EnumerateArray().Select(side => side.EnumerateArray().Select(piece =>
        {
            var row = piece[3].EnumerateArray().Select(c => H(c[0].GetDouble(), c[1].GetDouble(), c[2].GetDouble(),
                c[3].GetDouble())).ToArray();
            var knots = piece[2].EnumerateArray().Select(k => k.GetDouble()).ToArray();
            return new QuadCapPiece(piece[0][0].GetDouble(), piece[0][1].GetDouble(), new(piece[1].GetInt32(), row, knots));
        }).ToArray()).ToArray();
    }

    private static void Rotate(Span<HomogeneousPoint3d> row)
    {
        for (var i = 0; i < row.Length; i++)
        {
            var (p, weight) = row[i];
            row[i] = H(-p.Y, p.X, p.Z, weight);
        }
    }

    private static QuadCapPiece Piece(ReadOnlySpan<HomogeneousPoint3d> row, double start = 0, double end = 1)
    {
        var degree = row.Length - 1;
        return new(start, end, new(degree, row, SplineSpace.Polynomial(degree, 0, 1).Knots));
    }

    private static HomogeneousPoint3d H(double x, double y, double z = 0, double weight = 1) => new(new(x, y, z), weight);

    private static HomogeneousBSplineSurface? TryConstruct(QuadCapPiece[][] sides)
    {
        try
        {
            return FormFill.CreateQuadCap(sides[0], sides[1], sides[2], sides[3]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("quad_cap", "TEDTOOLKIT_QUAD_CAP_REFERENCE");
}
