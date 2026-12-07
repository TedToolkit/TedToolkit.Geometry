// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TubeCopeTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly Coordinate3 AlmostParallel = new(.99999901, .0014, 0);
    private static readonly TubeCopeMateRecord Mate = new(new(0, -150, 0), Y, 30, 300);
    private static readonly TubeCopeMateRecord ShallowMate = new(new(-.99999901, -.0014, 0), AlmostParallel, .005, 20);
    private static readonly TubeCopeBoundsRecord LineBounds = TubeCopeOperations.GetLineBounds(new(0, 100, 0), new(10, 100, 0), 20);

    [Test]
    public async Task Should_orient_and_validate_the_end_and_enclose_swept_pieces()
    {
        var plane = SketchPlaneRecord.YZ with { Origin = new(5, 0, 0) };
        var end = TubeCopeOperations.CreateTerminal(plane, 10, true);
        await SectionQueryTests.Compare("terminal-end", [.. Coordinates(end.Origin), .. Coordinates(end.Axis),
            .. Coordinates(end.SectionX), .. Coordinates(end.SectionY), end.Length]);
        await Assert.That(TubeCopeOperations.IsValidTerminal(end)).IsTrue();
        await Assert.That(TubeCopeOperations.IsValidTerminal(end with { SectionY = end.SectionX })).IsFalse();
        await Assert.That((await SectionQueryTests.Native("terminal-invalid"))[0]).IsEqualTo(1);
        await Assert.That(() => TubeCopeOperations.CreateTerminal(plane with { YAxis = plane.XAxis }, 10, false)).Throws<ArgumentException>();
        await SectionQueryTests.Compare("cope-line-box", [.. Coordinates(LineBounds.Min), .. Coordinates(LineBounds.Max)]);
        var arc = TubeCopeOperations.GetArcBounds(new(3, 4, 0), default, 2);
        await SectionQueryTests.Compare("cope-arc-box", [.. Coordinates(arc.Min), .. Coordinates(arc.Max)]);
    }

    [Test]
    [Arguments("fit-square")]
    [Arguments("fit-snap")]
    [Arguments("fit-off-axis")]
    [Arguments("fit-smaller")]
    [Arguments("fit-parallel")]
    [Arguments("fit-mate-start")]
    [Arguments("fit-mate-cope")]
    [Arguments("fit-mate-open")]
    [Arguments("fit-other-piece")]
    [Arguments("fit-short")]
    [Arguments("fit-near-unit")]
    [Arguments("fit-invalid")]
    public async Task Should_fit_the_mating_cylinder_or_identify_its_geometric_refusal(string key)
    {
        var length = key switch { "fit-short" => 7.12, "fit-near-unit" => 7.2, _ => 200 };
        var radius = length == 200 ? 20 : .005;
        var terminal = TubeCopeOperations.CreateTerminal(SketchPlaneRecord.YZ, length, false);
        var mate = key switch
        {
            "fit-snap" => Mate with { Origin = new(6e-8, -150, 0) },
            "fit-off-axis" => Mate with { Origin = new(20, -150, 0) },
            "fit-smaller" => Mate with { Radius = 15 },
            "fit-parallel" => Mate with { Origin = new(-150, 0, 0), Axis = X },
            "fit-mate-start" => Mate with { Origin = new(0, -10, 0) },
            "fit-mate-cope" => Mate with { CopedStart = 130 },
            "fit-mate-open" => Mate with { CopedStart = 129 },
            "fit-short" or "fit-near-unit" => ShallowMate,
            "fit-invalid" => Mate with { Axis = new(0, 2, 0) },
            _ => Mate,
        };
        TubeCopeBoundsRecord[] pieces = key == "fit-other-piece" ? [LineBounds] : [];
        var expected = await SectionQueryTests.Native(key);
        if (expected[0] == -1)
        {
            await Assert.That(TubeCopeOperations.IsValidMate(mate)).IsFalse();
            await Assert.That(() => TubeCopeOperations.TryFit(terminal, radius, mate, pieces, out _, out _)).Throws<ArgumentException>();
            return;
        }

        await Assert.That(TubeCopeOperations.IsValidMate(mate)).IsTrue();
        var success = TubeCopeOperations.TryFit(terminal, radius, mate, pieces, out var fit, out var refusal);
        await Assert.That(success).IsEqualTo(expected[0] == 0);
        var actual = refusal.Kind switch
        {
            TubeCopeRefusalKind.None => new double[] { 0, fit.SnappedOrigin.X, fit.SnappedOrigin.Y, fit.SnappedOrigin.Z, fit.Depth },
            TubeCopeRefusalKind.OffAxis => [(double)refusal.Kind, refusal.AxisDistance!.Value],
            TubeCopeRefusalKind.Smaller => [(double)refusal.Kind, refusal.Diameters!.Value.Mate, refusal.Diameters.Value.Stock],
            TubeCopeRefusalKind.Parallel => [(double)refusal.Kind, refusal.Sine!.Value],
            _ => [(double)refusal.Kind],
        };
        await SectionQueryTests.Compare(key, actual);
    }

    [Test]
    [Arguments("ends-clear", 30d, 40d)]
    [Arguments("ends-touch", 50d, 50d)]
    [Arguments("ends-margin", 50d, 49.999995)]
    [Arguments("ends-nan", double.NaN, 0d)]
    public async Task Should_detect_overlapping_end_cuts_and_invalid_depths(string key, double start, double end) =>
        await SectionQueryTests.Compare(key, [TubeCopeOperations.EndsCross(start, end, 100) ? 1 : 0]);

    [Test]
    [Arguments("template-square")]
    [Arguments("template-multi")]
    [Arguments("template-budget")]
    [Arguments("template-depth")]
    [Arguments("template-cancel")]
    [Arguments("template-near-unit")]
    [Arguments("template-invalid")]
    public async Task Should_develop_the_cut_from_seam_to_seam_or_report_a_refusal(string key)
    {
        var near = key == "template-near-unit";
        var multi = key == "template-multi";
        var terminal = TubeCopeOperations.CreateTerminal(SketchPlaneRecord.YZ, near ? 7.2 : 200, false);
        TubeCopeDefinitionRecord definition = new(terminal, near ? .005 : 20,
            multi ? [new(Y, 25), new(Z, 30)] : [key == "template-invalid" ? new(X, 20) : near ? new(AlmostParallel, .005) : new(Y, 20)],
            multi ? 40 : near ? 7.142854 : key == "template-depth" ? 10 : 20);
        definition = JsonSerializer.Deserialize<TubeCopeDefinitionRecord>(JsonSerializer.Serialize(definition))!;
        var seam = multi ? .7 : 0;
        var tolerance = multi ? .2 : near ? .01 : key == "template-budget" ? 1e-6 : .05;
        var expected = await SectionQueryTests.Native(key);
        if (expected[0] == -1)
        {
            await Assert.That(() => TubeCopeOperations.TryBuildTemplate(definition, seam, tolerance, 65536, out _, out _))
                .Throws<ArgumentException>();
            return;
        }
        if (expected[0] == 3)
        {
            await Assert.That(() => TubeCopeOperations.TryBuildTemplate(definition, seam, tolerance, 65536, out _, out _, new(true)))
                .Throws<OperationCanceledException>();
            return;
        }

        var success = TubeCopeOperations.TryBuildTemplate(definition, seam, tolerance, 65536, out var template, out var refusal);
        await Assert.That(success).IsEqualTo(expected[0] == 0);
        if (!success)
        {
            await Assert.That(template).IsNull();
            await SectionQueryTests.Compare(key, [(double)refusal]);
            return;
        }

        var points = template!.Points;
        var count = points.Length - 1;
        List<double> actual = [0, count, template.Circumference, template.OuterDiameter, .. Coordinates(template.SeamDirection)];
        for (var i = 0; i <= 8; i++)
        {
            var point = points[i * count / 8];
            actual.Add(point.X);
            actual.Add(point.Y);
        }
        await SectionQueryTests.Compare(key, [.. actual]);
        await Assert.That(points[0].X).IsEqualTo(0);
        await Assert.That(points[^1].X).IsEqualTo(template.Circumference);
        await Assert.That(points[^1].Y).IsEqualTo(points[0].Y);
        var back = TubeCopeConverter.ToRecord(TubeCopeConverter.ToKernel(template));
        await Assert.That(back.Points.SequenceEqual(points)).IsTrue();

        if (!near)
        {
            var largestError = 0d;
            foreach (var point in points)
            {
                var angle = seam + point.X / definition.Radius;
                var (sin, cos) = Math.SinCos(angle);
                var expectedStation = multi
                    ? Math.Max(Math.Sqrt(625 - 400 * sin * sin), Math.Sqrt(900 - 400 * cos * cos))
                    : 20 * Math.Abs(cos);
                largestError = Math.Max(largestError, Math.Abs(point.Y - expectedStation));
            }
            await Assert.That(largestError).IsLessThan(1e-8);
        }
    }

    private static double[] Coordinates(Coordinate3 point) => [point.X, point.Y, point.Z];
}
