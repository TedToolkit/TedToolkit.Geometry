using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class SlantedConicRimShellTests
{
    private const double Tilt = 20 * Math.PI / 180;
    private const double Tolerance = 2e-5;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_shell_a_slanted_cylinder_to_its_independently_rebuilt_inward_round(bool moved)
    {
        // solidcore-ops/src/offset/tests.rs::a_round_on_a_slanted_rim_shells_by_its_offset_surface.
        var placement = moved
            ? Transform3d.Identity.Rotate(new(1, 2, 3), .23).Translate(new(7, -6, 9))
            : Transform3d.Identity;
        var source = CreateRoundedCell(radius: 10, bottom: 0, capAxisHeight: 25, round: 2).Transform(placement);
        var independentCavity = CreateRoundedCell(radius: 9, bottom: 1, capAxisHeight: 25 - 1 / Math.Cos(Tilt), round: 1)
            .Transform(placement);
        var sourceVertices = source.Vertices.ToArray();
        var sourceEdgeTolerances = source.Edges.ToArray().Select(edge => edge.Tolerance).ToArray();
        var sourceTolerance = source.Tolerance;
        var shell = source.Shell(-1, tolerance: moved ? Tolerance : null);

        await Assert.That(source.Tolerance).IsEqualTo(sourceTolerance);
        await Assert.That(source.Edges.ToArray().Select(edge => edge.Tolerance).SequenceEqual(sourceEdgeTolerances)).IsTrue();
        var grown = false;
        for (var i = 0; i < sourceVertices.Length; i++)
        {
            var original = source.GetVertex(new(i));
            var retained = shell.GetVertex(new(i));
            await Assert.That(original.Tolerance).IsEqualTo(sourceVertices[i].Tolerance);
            await Assert.That(original.Point).IsEqualTo(sourceVertices[i].Point);
            await Assert.That(retained.Point).IsEqualTo(sourceVertices[i].Point);
            grown |= retained.Tolerance > sourceVertices[i].Tolerance;
        }
        if (moved)
            await Assert.That(grown).IsTrue();

        await Assert.That(shell.IsManifoldSolid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That((shell.Faces.Length, shell.Edges.Length, shell.Vertices.Length)).IsEqualTo((8, 10, 6));
        await Assert.That(shell.CheckTopology().Length).IsEqualTo(0);
        var validation = shell.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(", ", validation.Findings.ToArray()));
        BrepConverter.ToRecordWithRadialUses(shell).ValidateTopology(requireMatchingTrimParameters: true);

        var outerVolume = source.GetVolume(1e-8);
        var innerVolume = independentCavity.GetVolume(1e-8);
        await Assert.That(outerVolume).IsEqualTo(7793.04578713595).Within(2e-5);
        await Assert.That(innerVolume).IsEqualTo(5822.470715977015).Within(2e-5);
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(outerVolume - innerVolume).Within(2e-5);

        var capNormal = new Vector3d(0, -Math.Sin(Tilt), Math.Cos(Tilt));
        var top = new Point3d(0, 0, 25);
        if (!placement.TryInvert(out var inverse))
            throw new InvalidOperationException("The test placement must be invertible.");
        var faces = shell.Faces.ToArray();
        var rounds = faces.Where(face => face.SurfaceLabel is ExactRoundFaceLabel)
            .OrderBy(face => ((ExactRoundFaceLabel)face.SurfaceLabel!).Radius).ToArray();
        await Assert.That(rounds.Length).IsEqualTo(2);
        var expectedRadii = new[] { 1d, 2d };
        for (var i = 0; i < rounds.Length; i++)
        {
            var label = (ExactRoundFaceLabel)rounds[i].SurfaceLabel!;
            await Assert.That(label.Class).IsEqualTo(ExactRoundClass.Conic);
            await Assert.That(label.Radius).IsEqualTo(expectedRadii[i]).Within(1e-10);
            await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(label, rounds[i].NurbsForm)).IsTrue();
            var leader = label.Leader!;
            foreach (var f in new[] { 0d, .125, .25, .5, .75, .875, 1d })
            {
                var point = inverse.Transform(leader.Evaluate(double.Lerp(leader.DomainStart, leader.DomainEnd, f)));
                await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(8d).Within(1e-8);
                await Assert.That(point.GetSignedProjection(top, capNormal)).IsEqualTo(-2d).Within(1e-8);
            }
        }

        var cylinderRadii = faces.Where(face => face.SurfaceLabel is not ExactRoundFaceLabel)
            .Select(face => face.NurbsForm.TryRecognizeAnalyticSupport(0, out var found) ? found.Support : null)
            .OfType<CylinderSurface3d>().Select(cylinder => cylinder.Radius).Order().ToArray();
        await Assert.That(cylinderRadii.Length).IsEqualTo(2);
        await Assert.That(cylinderRadii[0]).IsEqualTo(9d).Within(1e-8);
        await Assert.That(cylinderRadii[1]).IsEqualTo(10d).Within(1e-8);
        await Assert.That(CountCaps(slanted: false, 0)).IsEqualTo(1);
        await Assert.That(CountCaps(slanted: false, 1)).IsEqualTo(1);
        await Assert.That(CountCaps(slanted: true, 0)).IsEqualTo(1);
        await Assert.That(CountCaps(slanted: true, -1)).IsEqualTo(1);

        for (var i = 0; i < shell.Edges.Length; i++)
        {
            var edge = shell.GetEdge(new(i));
            var radial = shell.GetRadialEdgeUses(new(i)).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            foreach (var use in radial)
            {
                var face = shell.GetFace(use.Face);
                var trim = shell.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                foreach (var fraction in new[] { 0d, .13, .37, .61, .89, 1d })
                {
                    var uv = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, fraction));
                    var space = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                    var lift = face.Surface.Evaluate(uv.X, uv.Y);
                    await Assert.That(lift.OffsetFrom(space).Length).IsLessThan(Tolerance / 4);
                }
            }
        }

        var cavity = shell.ClassifyPoint(placement.Transform(new Point3d(.3, .6, 10.3)), includeBoundary: false);
        var material = shell.ClassifyPoint(placement.Transform(new Point3d(9.5, .2, 10.5)), includeBoundary: false);
        await Assert.That(cavity.Location).IsEqualTo(BrepPointLocation.Region);
        await Assert.That(material.Location).IsEqualTo(BrepPointLocation.Region);
        var voidRegion = shell.GetRegion(cavity.Region!.Value);
        await Assert.That(voidRegion.IsVoid && !voidRegion.IsExterior).IsTrue();
        await Assert.That(shell.GetRegion(material.Region!.Value).IsVoid).IsFalse();
        await Assert.That(source.GetMaterialCensus()).IsEqualTo((1, 0));

        int CountCaps(bool slanted, double level) => faces.Count(face => face.NurbsForm.ControlPoints.ToArray()
            .Select(point => inverse.Transform(point))
            .All(control => Math.Abs((slanted ? control.GetSignedProjection(top, capNormal) : control.Z) - level) <= 1e-8));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_shell_outward_from_the_same_slanted_leader_and_keep_the_bottom_intersection_sharp(bool moved)
    {
        var placement = moved
            ? Transform3d.Identity.Rotate(new(1, 2, 3), .23).Translate(new(7, -6, 9))
            : Transform3d.Identity;
        if (!placement.TryInvert(out var inverse))
            throw new InvalidOperationException("The test placement must be invertible.");
        var source = CreateRoundedCell(radius: 10, bottom: 0, capAxisHeight: 25, round: 2).Transform(placement);
        var expanded = CreateRoundedCell(radius: 11, bottom: -1, capAxisHeight: 25 + 1 / Math.Cos(Tilt), round: 3)
            .Transform(placement);
        var sourceVertices = source.Vertices.ToArray();
        var sourceEdges = source.Edges.ToArray();
        var shell = source.Shell(1, tolerance: Tolerance);

        await Assert.That(source.Vertices.ToArray().SequenceEqual(sourceVertices)).IsTrue();
        await Assert.That(source.Edges.ToArray().SequenceEqual(sourceEdges)).IsTrue();
        await Assert.That(source.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(shell.IsManifoldSolid).IsTrue();
        await Assert.That((shell.Faces.Length, shell.Edges.Length, shell.Vertices.Length)).IsEqualTo((8, 10, 6));
        var validation = shell.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(", ", validation.Findings.ToArray()));

        var record = BrepConverter.ToRecordWithRadialUses(shell);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var exchanged = BrepConverter.ToKernel(record, validateTopology: true);
        var exchangeValidation = exchanged.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(exchangeValidation.IsValid).IsTrue().Because(string.Join(", ", exchangeValidation.Findings.ToArray()));
        for (var i = 0; i < exchanged.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = exchanged.GetEdge(id);
            var radial = exchanged.GetRadialEdgeUses(id).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            foreach (var use in radial)
            {
                var face = exchanged.GetFace(use.Face);
                var trim = exchanged.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                foreach (var f in new[] { 0d, .23, .61, .87, 1d })
                {
                    var uv = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, f));
                    var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                    var spatial = edge.Curve.Evaluate(edge.Interval.Evaluate(f));
                    await Assert.That(lifted.OffsetFrom(spatial).Length).IsLessThan(Tolerance / 4);
                }
            }
        }

        var originalVolume = SlantedCellVolume(roundRadius: 2);
        var expandedVolume = SlantedCellVolume(roundRadius: 3);
        await Assert.That(source.GetVolume(1e-8)).IsEqualTo(originalVolume).Within(2e-5);
        await Assert.That(expanded.GetVolume(1e-8)).IsEqualTo(expandedVolume).Within(2e-5);
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(expandedVolume - originalVolume).Within(2e-5);

        var capNormal = new Vector3d(0, -Math.Sin(Tilt), Math.Cos(Tilt));
        var top = new Point3d(0, 0, 25);
        var faces = shell.Faces.ToArray();
        var rounds = faces.Where(face => face.SurfaceLabel is ExactRoundFaceLabel)
            .OrderBy(face => ((ExactRoundFaceLabel)face.SurfaceLabel!).Radius).ToArray();
        await Assert.That(rounds.Length).IsEqualTo(2);
        for (var i = 0; i < rounds.Length; i++)
        {
            var label = (ExactRoundFaceLabel)rounds[i].SurfaceLabel!;
            await Assert.That(label.Class).IsEqualTo(ExactRoundClass.Conic);
            await Assert.That(label.Radius).IsEqualTo(2 + i).Within(1e-10);
            await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(label, rounds[i].NurbsForm)).IsTrue();
            var leader = label.Leader!;
            for (var sample = 0; sample <= 8; sample++)
            {
                var point = inverse.Transform(leader.Evaluate(double.Lerp(leader.DomainStart, leader.DomainEnd, sample / 8d)));
                await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(8).Within(1e-8);
                await Assert.That(point.GetSignedProjection(top, capNormal)).IsEqualTo(-2).Within(1e-8);
            }
        }
        foreach (var level in new[] { 0d, 1d })
        {
            await Assert.That(faces.Count(face => face.NurbsForm.ControlPoints.ToArray().All(control =>
                Math.Abs(inverse.Transform(control).GetSignedProjection(top, capNormal) - level) < 1e-8))).IsEqualTo(1);
        }

        // A rounded positive offset would omit the diagonal material point beside the new
        // sharp base circle. That circle must join the translated disk to the expanded cylinder.
        foreach (var (radius, z) in new[] { (10d, 0d), (11d, -1d) })
        {
            var rim = Enumerable.Range(0, shell.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
            {
                var edge = shell.GetEdge(id);
                return edge.StartVertex == edge.EndVertex &&
                    Math.Abs(inverse.Transform(edge.Curve.Evaluate(edge.Interval.Midpoint)).Z - z) < 1e-8;
            });
            var radial = shell.GetRadialEdgeUses(rim).ToArray();
            await Assert.That(radial.Length).IsEqualTo(2);
            await Assert.That(radial.Count(use => shell.GetFace(use.Face).NurbsForm.ControlPoints.ToArray().All(control =>
                Math.Abs(inverse.Transform(control).Z - z) < 1e-8))).IsEqualTo(1);
            await Assert.That(radial.Count(use => shell.GetFace(use.Face).NurbsForm.TryRecognizeAnalyticSupport(0, out var proof) &&
                proof.IsCertified && proof.Support is CylinderSurface3d cylinder && Math.Abs(cylinder.Radius - radius) < 1e-8))
                .IsEqualTo(1);
            var curve = shell.GetEdge(rim);
            for (var sample = 0; sample <= 8; sample++)
            {
                var point = inverse.Transform(curve.Curve.Evaluate(curve.Interval.Evaluate(sample / 8d)));
                await Assert.That(point.Z).IsEqualTo(z).Within(1e-8);
                await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(radius).Within(1e-8);
            }
        }

        var voidRegion = await Classify(new(.3, .6, 10.3));
        await Assert.That(voidRegion.IsVoid && !voidRegion.IsExterior).IsTrue();
        var material = await Classify(new(10.85, .02, -.85));
        await Assert.That(!material.IsVoid && !material.IsExterior).IsTrue();
        var exterior = await Classify(new(11.25, .02, 10));
        await Assert.That(exterior.IsExterior).IsTrue();

        async Task<BrepRegion> Classify(Point3d local)
        {
            var hit = shell.ClassifyPoint(placement.Transform(local), includeBoundary: false);
            await Assert.That(hit.Location).IsEqualTo(BrepPointLocation.Region);
            return shell.GetRegion(hit.Region!.Value);
        }
    }

    [Test]
    public async Task Should_refuse_outward_slanted_shell_openings()
    {
        var source = CreateRoundedCell(radius: 10, bottom: 0, capAxisHeight: 25, round: 2);
        await Assert.That(() => source.Shell(1, [new(2)], Tolerance)).Throws<NotSupportedException>();
    }

    private static double SlantedCellVolume(double roundRadius)
    {
        const double leaderRadius = 8;
        const double centerBottom = 2;
        var cosine = Math.Cos(Tilt);
        var slope = Math.Tan(Tilt);
        var height = 25 - 2 / cosine - centerBottom;

        const int intervals = 128;
        var step = (Math.PI / 2) / intervals;
        var sum = Speed(0) + Speed(Math.PI / 2);
        for (var i = 1; i < intervals; i++)
            sum += (i % 2 == 0 ? 2 : 4) * Speed(i * step);
        var leaderPerimeter = 4 * step * sum / 3;

        // Steiner's volume for the center cell, with the lower cylinder/disk intersection
        // filled to its sharp corner. The sharp strip contributes pi*((2-pi/2)*R*r²+r³/3).
        var area = Math.PI * leaderRadius * leaderRadius * (1 + 1 / cosine) + 2 * Math.PI * leaderRadius * height;
        var curvature = Math.PI * height + 2 * Math.PI * leaderRadius + Math.PI * leaderPerimeter / 4;
        return Math.PI * leaderRadius * leaderRadius * height + area * roundRadius +
            curvature * roundRadius * roundRadius + 5 * Math.PI * roundRadius * roundRadius * roundRadius / 3;

        double Speed(double angle) => leaderRadius * double.Hypot(1, slope * Math.Cos(angle));
    }

    [Test]
    public async Task Should_refuse_a_collapsed_inward_round_and_a_wrong_contact_side()
    {
        var source = CreateRoundedCell(radius: 10, bottom: 0, capAxisHeight: 25, round: 2);
        await Assert.That(() => source.Shell(-2, tolerance: Tolerance)).Throws<NotSupportedException>();
        await Assert.That(() => source.Shell(-1, [new(2)], Tolerance)).Throws<NotSupportedException>();

        var malformed = WithRoundLabel(source, definition => definition with
        {
            First = definition.First with { CenterOffset = -definition.First.CenterOffset },
        });
        await Assert.That(malformed.IsManifoldSolid).IsTrue();
        await Assert.That(() => malformed.Shell(-1, tolerance: Tolerance)).Throws<NotSupportedException>();
        await Assert.That(() => malformed.Shell(1, tolerance: Tolerance)).Throws<NotSupportedException>();
    }

    [Test]
    [Arguments(0d)]
    [Arguments(-2d)]
    public async Task Should_refuse_a_nonpositive_authored_round_radius(double radius)
    {
        var source = CreateRoundedCell(radius: 10, bottom: 0, capAxisHeight: 25, round: 2);
        var malformed = WithRoundLabel(source, definition => definition with { Radius = radius });
        await Assert.That(malformed.IsManifoldSolid).IsTrue();
        await Assert.That(() => malformed.Shell(-1, tolerance: Tolerance)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_the_bottom_cap_when_its_trim_stays_in_the_old_chart()
    {
        var source = CreateRoundedCell(radius: 10, bottom: 0, capAxisHeight: 25, round: 2);
        var faces = source.Faces.ToArray();
        var bottom = Array.FindIndex(faces, face => face.NurbsForm.ControlPoints.ToArray().All(point => Math.Abs(point.Z) <= 1e-10));
        var cap = faces[bottom];
        var bounds = cap.NurbsForm.ActiveSurfaceBounds;
        var u = bounds.U.Midpoint;
        var v = bounds.V.Midpoint;
        var expanded = new Bounds2d(u + 1.0001 * (bounds.Min.X - u), v + 1.0001 * (bounds.Min.Y - v),
            u + 1.0001 * (bounds.Max.X - u), v + 1.0001 * (bounds.Max.Y - v));
        var reparameterized = cap.NurbsForm.Reparameterize(expanded);
        faces[bottom] = new(reparameterized, cap.Loops.ToArray(), cap.FirstSideIsReversed);
        var malformed = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), faces,
            source.Shells.ToArray(), source.Regions.ToArray(), source.Tolerance);

        var use = source.GetLoop(cap.Loops[0]).Edges[0];
        var edge = source.GetEdge(use.Edge);
        var trim = use.ParameterCurve;
        var uv = trim.Evaluate(double.Lerp(trim.DomainStart, trim.DomainEnd, .375));
        var space = edge.Curve.Evaluate(edge.Interval.Evaluate(.375));
        await Assert.That(cap.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(space).Length).IsLessThan(1e-10);
        await Assert.That(reparameterized.Evaluate(uv.X, uv.Y).OffsetFrom(space).Length).IsGreaterThan(20 * Tolerance);
        await Assert.That(malformed.IsManifoldSolid).IsTrue();
        await Assert.That(() => malformed.Shell(-1, tolerance: Tolerance)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_a_material_shift_of_the_rounds_interior_parameter_break()
    {
        var source = CreateRoundedCell(radius: 10, bottom: 0, capAxisHeight: 25, round: 2);
        var faces = source.Faces.ToArray();
        var round = Array.FindIndex(faces, face => face.SurfaceLabel is ExactRoundFaceLabel);
        var face = faces[round];
        var form = face.NurbsForm;
        var domain = form.ActiveSurfaceBounds;
        var breaks = form.KnotsU.ToArray();
        var interior = breaks.First(knot => knot > domain.U.Min && knot < domain.U.Max);
        for (var i = 0; i < breaks.Length; i++)
            if (breaks[i] == interior)
                breaks[i] += 1e-4 * domain.Width;
        var warped = new BSplineSurface(form.DegreeU, form.DegreeV, form.ControlPoints, breaks, form.KnotsV, form.Weights);
        faces[round] = new(warped, face.Loops.ToArray(), face.FirstSideIsReversed, surfaceLabel: face.SurfaceLabel);
        var malformed = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), faces,
            source.Shells.ToArray(), source.Regions.ToArray(), source.Tolerance);

        var shift = warped.Evaluate(interior, domain.V.Midpoint).OffsetFrom(form.Evaluate(interior, domain.V.Midpoint)).Length;
        await Assert.That(shift).IsGreaterThan(20 * Tolerance);
        await Assert.That(malformed.IsManifoldSolid).IsTrue();
        await Assert.That(() => malformed.Shell(-1, tolerance: Tolerance)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_a_real_endpoint_displacement_below_the_trim_fit()
    {
        var placement = Transform3d.Identity.Rotate(new(1, 2, 3), .23).Translate(new(7, -6, 9));
        var source = CreateRoundedCell(radius: 10, bottom: 0, capAxisHeight: 25, round: 2).Transform(placement);
        var round = new BrepFaceId(Array.FindIndex(source.Faces.ToArray(), face => face.SurfaceLabel is ExactRoundFaceLabel));
        var wall = new BrepFaceId(Array.FindIndex(source.Faces.ToArray(), face =>
            face.NurbsForm.TryRecognizeAnalyticSupport(0, out var support) && support.Support is CylinderSurface3d));
        var rail = source.GetFaceEdgeIds(round).Single(id => source.GetRadialEdgeUses(id).ToArray().Any(use => use.Face == wall));
        var id = source.GetEdge(rail).StartVertex!.Value;
        var vertices = source.Vertices.ToArray();
        var vertex = vertices[id.Index];
        vertices[id.Index] = vertex with { Point = vertex.Point.Along(placement.ZAxis, 2e-8) };
        var displaced = new Brep(vertices, source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray(), source.Tolerance);

        var check = displaced.CheckOutwardSolid();
        await Assert.That(check.Status).IsEqualTo(BrepSolidCheckStatus.InvalidToleranceGap);
        await Assert.That(check.Gaps!.Issues.ToArray().Any(gap => gap.Vertex == id && gap.Distance > 1e-8 && gap.Distance < source.Tolerance / 8)).IsTrue();
        await Assert.That(() => displaced.Shell(-1, tolerance: Tolerance)).Throws<ArgumentException>();
        await Assert.That(displaced.GetVertex(id).Tolerance).IsEqualTo(vertex.Tolerance);
    }

    private static Brep WithRoundLabel(Brep source, Func<ExactRoundFaceLabel, ExactRoundFaceLabel> change)
    {
        var faces = source.Faces.ToArray();
        var round = Array.FindIndex(faces, face => face.SurfaceLabel is ExactRoundFaceLabel);
        faces[round] = faces[round].WithSurfaceLabel(change((ExactRoundFaceLabel)faces[round].SurfaceLabel!));
        return new(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), faces,
            source.Shells.ToArray(), source.Regions.ToArray(), source.Tolerance);
    }

    private static Brep CreateRoundedCell(double radius, double bottom, double capAxisHeight, double round)
    {
        var sharp = BrepPrimitives.CreateConeWithEllipticEnds(Frame3d.Identity.Translate(new(0, 0, bottom)), radius, radius,
            capAxisHeight - bottom, default, new(0, 20));
        var rim = Enumerable.Range(0, sharp.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = sharp.GetEdge(id);
            return edge.StartVertex is { } vertex && edge.EndVertex == vertex &&
                Math.Abs(sharp.GetVertex(vertex).Point.Z - capAxisHeight) <= 1e-8;
        });
        if (!ExactRoundBuilder.TryInsertExactConicRim(sharp, [rim], round, out var result, Tolerance))
            throw new InvalidOperationException("The independent sharp stock must admit its exact conic round.");
        return result;
    }
}
