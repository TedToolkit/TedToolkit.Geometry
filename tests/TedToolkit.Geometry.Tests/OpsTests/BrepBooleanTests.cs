using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepBooleanTests
{
    [Test]
    [Arguments("corner")]
    [Arguments("double-loop")]
    [Arguments("nested")]
    [Arguments("disjoint")]
    public async Task Should_return_closed_portable_results_matching_the_native_material_operations(string key)
    {
        var (first, second) = key == "nested"
            ? (BrepPrimitives.CreateBox(Frame3d.Identity, 8, 9, 10),
                BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2, 3, 4)), 2, 3, 4))
            : IntersectBodyFacesTests.Operands(key);
        var a = BrepConverter.ToRecord(first);
        var b = BrepConverter.ToRecord(second);
        var geometry = new List<double>();
        var topology = new List<double>();
        foreach (var operation in new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference })
        {
            var record = BrepOperations.Boolean(a, b, operation);
            var body = BrepConverter.ToKernel(record, validateTopology: true);
            var census = body.GetMaterialCensus();
            geometry.AddRange([body.Faces.Length, body.GetSurfaceArea(), body.GetVolume()]);
            topology.AddRange([body.Vertices.Length, body.Edges.Length, census.SolidCount, census.VoidCount]);
            await Assert.That(body.CheckTopology()).IsEmpty();
            if (body.Faces.IsEmpty)
            {
                await Assert.That(body.Regions.Length).IsEqualTo(1);
                await Assert.That(body.Regions[0].IsExterior).IsTrue();
            }
            else
            {
                await Assert.That(body.IsManifoldSolid).IsTrue();
                var check = body.CheckBrep(BrepValidationLevel.Full);
                if (!check.IsValid)
                    throw new InvalidOperationException($"{key} {operation} did not pass full validation. " +
                        $"Topology {string.Join(", ", check.TopologyIssues)}. Vertex tolerances {string.Join(", ", check.VertexToleranceIssues)}. " +
                        $"Findings {string.Join(", ", check.Findings)}.");
                for (var i = 0; i < body.Edges.Length; i++)
                    await Assert.That(body.GetRadialEdgeUses(new(i)).Length).IsEqualTo(2);
            }
            if (key == "nested" && operation == BrepBooleanOperation.Difference)
            {
                var center = body.ClassifyPoint(new(3, 4.5, 6));
                await Assert.That(center.Region.HasValue).IsTrue();
                var cavity = body.GetRegion(center.Region!.Value);
                await Assert.That(cavity.IsVoid && !cavity.IsExterior).IsTrue();
                var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01));
                await Assert.That(mesh.Triangles.IsEmpty).IsFalse();
            }
        }
        var native = await CurvatureSampleReference.Read();
        await SurfaceControlNetEditTests.CheckValues(geometry.ToArray(), native[$"boolean-face-selection-{key}"], 1e-8);
        await SurfaceControlNetEditTests.CheckValues(topology.ToArray(), native[$"boolean-result-topology-{key}"], 0);
        await Assert.That(first.Faces.Length).IsEqualTo(6);
        await Assert.That(second.Faces.Length).IsEqualTo(6);
    }

    [Test]
    [Arguments("axial-overlap-cylinder", false)]
    [Arguments("axial-overlap-cylinder", true)]
    [Arguments("axial-contained-cylinder", false)]
    [Arguments("axial-overlap-cone", false)]
    [Arguments("axial-overlap-annulus", false)]
    [Arguments("axial-overlap-annulus", true)]
    [Arguments("axial-shifted-cylinder", false)]
    [Arguments("axial-shifted-cylinder", true)]
    [Arguments("axial-shifted-contained", false)]
    [Arguments("axial-shifted-cone", false)]
    [Arguments("axial-shifted-cone", true)]
    [Arguments("axial-shifted-annulus", false)]
    [Arguments("axial-shifted-swapped-cylinder", false)]
    [Arguments("axial-shifted-equal-cylinder", false)]
    [Arguments("axial-shifted-equal-annulus", false)]
    [Arguments("axial-shifted-flush-cylinder", false)]
    public async Task Should_resolve_partial_coincident_axial_bands_with_exact_rim_sections(string key, bool changeAxis)
    {
        var atTwo = Frame3d.Identity.Translate(new(0, 0, 2));
        var (first, second) = key switch
        {
            "axial-overlap-cone" or "axial-shifted-cone" => (BrepPrimitives.CreateCone(Frame3d.Identity, 2, 4, 4),
                BrepPrimitives.CreateCone(atTwo, 3, 5, 4)),
            "axial-overlap-annulus" or "axial-shifted-annulus" => (BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1.5, 3, 0, 360),
                BrepPrimitives.CreateCylindricalBox(atTwo, 4, 1.5, 3, 0, 360)),
            "axial-contained-cylinder" or "axial-shifted-contained" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4),
                BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(0, 0, 1)), 3, 2)),
            "axial-shifted-equal-cylinder" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4),
                BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4)),
            "axial-shifted-equal-annulus" => (BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1.5, 3, 0, 360),
                BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1.5, 3, 0, 360)),
            "axial-shifted-flush-cylinder" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4),
                BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2)),
            _ => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4), BrepPrimitives.CreateCylinder(atTwo, 3, 3)),
        };
        if (changeAxis && key == "axial-overlap-cylinder")
            second = second.Transform(new(new(0, 0, 7), new(1, 0, 0), new(0, -1, 0), new(0, 0, -1)));
        if (changeAxis && key == "axial-overlap-annulus")
        {
            var transform = new Transform3d(new(3, -5, 8), new(0, 1, 0), new(0, 0, 1), new(1, 0, 0));
            first = first.Transform(transform);
            second = second.Transform(transform);
        }
        var shifted = key.StartsWith("axial-shifted-", StringComparison.Ordinal);
        var separatedDifference = key is "axial-contained-cylinder" or "axial-shifted-contained";
        var sameSpan = key.StartsWith("axial-shifted-equal-", StringComparison.Ordinal);
        if (shifted && changeAxis)
        {
            var wall = new BrepFaceId(Array.FindIndex(second.Faces.ToArray(), face => face.SurfaceLabel is CylinderFaceLabel or ConeFaceLabel));
            var domain = second.GetFace(wall).Surface.ActiveSurfaceBounds.U;
            await Assert.That(second.TryMovePeriodicBandSeam(wall, domain.Evaluate(.125), out var moved)).IsTrue();
            second = moved;
        }
        else if (shifted)
            second = second.Rotate(default, new(0, 0, 1), Math.PI / 4);
        if (key == "axial-shifted-swapped-cylinder")
            (first, second) = (second, first);
        var native = await CurvatureSampleReference.Read();
        var geometry = native[$"boolean-face-selection-{key}"];
        var topology = native[$"boolean-result-topology-{key}"];
        var vertexCoordinates = shifted ? native[$"boolean-result-vertices-{key}"] : [];
        var coordinateOffset = 0;
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var operation = operations[i];
            var result = CombineThroughRecord(first, second, operation);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(relativeTolerance: 1e-9),
                result.GetVolume(relativeTolerance: 1e-9)], geometry.AsSpan(3 * i, 3).ToArray(), 5e-7);
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
            if (shifted)
                coordinateOffset = await CheckNativeVertices(result, vertexCoordinates, coordinateOffset, $"{key} {operation}");
            if (result.Faces.IsEmpty)
            {
                await Assert.That(result.Regions.Length).IsEqualTo(1);
                await Assert.That(result.Regions[0].IsExterior).IsTrue();
                continue;
            }
            await Assert.That(result.IsManifoldSolid).IsTrue();
            var isWholePrimary = sameSpan || operation == BrepBooleanOperation.Union && (separatedDifference || key == "axial-shifted-flush-cylinder");
            if (!isWholePrimary)
            {
                var check = result.CheckBrep(BrepValidationLevel.Full);
                if (!check.IsValid)
                    throw new InvalidOperationException($"Invalid {key} {operation}. {string.Join(", ", check.Findings)}.");
            }
            if (separatedDifference && operation == BrepBooleanOperation.Difference)
            {
                var bottom = result.ClassifyPoint(new(0, 0, .5));
                var gap = result.ClassifyPoint(new(0, 0, 2));
                var top = result.ClassifyPoint(new(0, 0, 3.5));
                await Assert.That(result.GetRegion(bottom.Region!.Value).IsExterior).IsFalse();
                await Assert.That(result.GetRegion(gap.Region!.Value).IsExterior).IsTrue();
                await Assert.That(result.GetRegion(top.Region!.Value).IsExterior).IsFalse();
                await Assert.That(bottom.Region).IsNotEqualTo(top.Region);
            }
        }
    }

    [Test]
    [Arguments("step")]
    [Arguments("cavity")]
    [Arguments("annuli")]
    [Arguments("frusta")]
    [Arguments("touch")]
    [Arguments("separated")]
    public async Task Should_revolve_the_selected_meridian_regions_for_different_coaxial_profiles(string shape)
    {
        var baseFrame = Frame3d.Identity;
        var atTwo = baseFrame.Translate(new(0, 0, 2));
        var (first, second) = shape switch
        {
            "cavity" => (BrepPrimitives.CreateCylinder(baseFrame, 4, 6), BrepPrimitives.CreateCylinder(atTwo, 2, 2)),
            "annuli" => (BrepPrimitives.CreateCylindricalBox(baseFrame, 4, 1.5, 3.5, 0, 360),
                BrepPrimitives.CreateCylindricalBox(atTwo, 4, 2.5, 4.5, 0, 360)),
            "frusta" => (BrepPrimitives.CreateCone(baseFrame, 2, 4, 4),
                BrepPrimitives.CreateCone(baseFrame.Translate(new(0, 0, 1)), 4.5, 1.5, 4)),
            "touch" => (BrepPrimitives.CreateCylinder(baseFrame, 3, 2), BrepPrimitives.CreateCylinder(atTwo, 2, 3)),
            "separated" => (BrepPrimitives.CreateCylindricalBox(baseFrame, 4, 1, 2, 0, 360),
                BrepPrimitives.CreateCylindricalBox(atTwo, 4, 3, 4, 0, 360)),
            _ => (BrepPrimitives.CreateCylinder(baseFrame, 4, 4), BrepPrimitives.CreateCylinder(atTwo, 2, 4)),
        };
        var key = $"axial-radial-{shape}";
        var native = await CurvatureSampleReference.Read();
        var geometry = native[$"boolean-face-selection-{key}"];
        var topology = native[$"boolean-result-topology-{key}"];
        var positions = native[$"boolean-result-vertices-{key}"];
        var coordinateOffset = 0;
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var operation = operations[i];
            var result = CombineThroughRecord(first, second, operation);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(relativeTolerance: 1e-9),
                result.GetVolume(relativeTolerance: 1e-9)], geometry.AsSpan(3 * i, 3).ToArray(), 1e-6);
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
            coordinateOffset = await CheckNativeVertices(result, positions, coordinateOffset, $"{shape} {operation}");
            await Assert.That(result.CheckTopology()).IsEmpty();
            if (result.Faces.IsEmpty)
                continue;
            await Assert.That(result.IsManifoldSolid).IsTrue();
            var retainsOperand = shape == "cavity" && operation != BrepBooleanOperation.Difference ||
                shape is "touch" or "separated" && operation == BrepBooleanOperation.Difference;
            if (!retainsOperand)
            {
                var check = result.CheckBrep(BrepValidationLevel.Full);
                if (!check.IsValid)
                    throw new InvalidOperationException($"Invalid {shape} {operation}. {string.Join(", ", check.Findings)}.");
            }
            if (shape == "cavity" && operation == BrepBooleanOperation.Difference)
            {
                var cavity = result.GetRegion(result.ClassifyPoint(new(0, 0, 3)).Region!.Value);
                var material = result.GetRegion(result.ClassifyPoint(new(3, 0, 3)).Region!.Value);
                await Assert.That(cavity.IsVoid).IsTrue();
                await Assert.That(cavity.IsExterior).IsFalse();
                await Assert.That(material.IsVoid).IsFalse();
            }
        }
    }

    private static async Task<int> CheckNativeVertices(Brep result, double[] coordinates, int offset, string context)
    {
        var points = result.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        for (var i = 0; i < result.Vertices.Length; i++, offset += 3)
        {
            Point3d expected = new(coordinates[offset], coordinates[offset + 1], coordinates[offset + 2]);
            var match = points.FindIndex(point => point.OffsetFrom(expected).Length <= 1e-8);
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"{context} vertex {expected}");
            points.RemoveAt(match);
        }
        return offset;
    }

    [Test]
    [Arguments("eighth-turn", .125)]
    [Arguments("quarter-turn", .25)]
    public async Task Should_move_a_periodic_band_seam_without_moving_its_surface(string key, double fraction)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2);
        var id = new BrepFaceId(Array.FindIndex(body.Faces.ToArray(), face => face.SurfaceLabel is CylinderFaceLabel));
        var original = body.GetFace(id).Surface.ActiveSurfaceBounds;
        var parameter = original.U.Evaluate(fraction);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        await Assert.That(BrepOperations.TryMovePeriodicBandSeam(record, id, original.U.Min, out var unchanged)).IsFalse();
        await Assert.That(ReferenceEquals(record, unchanged)).IsTrue();
        await Assert.That(BrepOperations.TryMovePeriodicBandSeam(record, id, parameter, out var moved)).IsTrue();
        var turned = BrepConverter.ToKernel(moved, validateTopology: true);
        await Assert.That(turned.GetFace(id).Surface.DomainU.Start).IsEqualTo(parameter);
        await Assert.That(body.GetFace(id).Surface.DomainU.Start).IsEqualTo(original.U.Min);
        var check = turned.CheckBrep(BrepValidationLevel.Full);
        if (!check.IsValid)
            throw new InvalidOperationException($"Invalid reseamed body. {string.Join(", ", check.Findings)}.");
        var census = turned.GetMaterialCensus();
        var points = turned.Vertices.ToArray().Select(vertex => vertex.Point).OrderBy(point => point.Z).ToArray();
        var native = await CurvatureSampleReference.Read();
        await SurfaceControlNetEditTests.CheckValues([turned.Faces.Length, turned.GetSurfaceArea(relativeTolerance: 1e-9),
            turned.GetVolume(relativeTolerance: 1e-9), turned.Vertices.Length, turned.Edges.Length, census.SolidCount, census.VoidCount,
            .. points.SelectMany(point => new[] { point.X, point.Y, point.Z })], native[$"turn-periodic-band-seam-{key}"], 2e-7);
    }

    [Test]
    [Arguments("shifted-cylinder")]
    [Arguments("shifted-frustum")]
    [Arguments("shifted-annulus")]
    public async Task Should_join_different_periodic_seam_phases_and_keep_native_rim_breaks(string key)
    {
        var end = Frame3d.Identity.Translate(new(0, 0, 2));
        var (first, second) = key switch
        {
            "shifted-annulus" => (BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 2, 1.5, 3, 0, 360),
                BrepPrimitives.CreateCylindricalBox(end, 4, 1.5, 3, 0, 360)),
            "shifted-frustum" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2),
                BrepPrimitives.CreateCone(end, 3, 1.5, 4)),
            _ => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2), BrepPrimitives.CreateCylinder(end, 3, 4)),
        };
        second = second.Rotate(default, new(0, 0, 1), Math.PI / 4);
        var native = await CurvatureSampleReference.Read();
        var geometry = native[$"boolean-face-selection-{key}"];
        var topology = native[$"boolean-result-topology-{key}"];
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var result = CombineThroughRecord(first, second, operations[i]);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(relativeTolerance: 1e-9),
                result.GetVolume(relativeTolerance: 1e-9)], geometry.AsSpan(3 * i, 3).ToArray(), 5e-7);
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
            if (operations[i] != BrepBooleanOperation.Union)
                continue;
            var check = result.CheckBrep(BrepValidationLevel.Full);
            if (!check.IsValid)
                throw new InvalidOperationException($"Invalid {key} result. {string.Join(", ", check.Findings)}.");
            var measuredBreaks = result.Vertices.ToArray().Count(vertex => Math.Abs(vertex.Point.Z - 2) < 1e-10);
            await Assert.That(measuredBreaks).IsEqualTo(key == "shifted-frustum" ? 2 : 0);
        }
    }

    [Test]
    [Arguments("continued-cylinder", false)]
    [Arguments("continued-cone", false)]
    [Arguments("continued-cone", true)]
    [Arguments("continued-annulus", false)]
    public async Task Should_consolidate_straight_periodic_wall_bands_and_rebuild_their_seams(string shape, bool reverseRims)
    {
        var end = Frame3d.Identity.Translate(new(0, 0, 2));
        var (first, second) = shape switch
        {
            "continued-annulus" => (BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 2, 1.5, 3, 0, 360),
                BrepPrimitives.CreateCylindricalBox(end, 4, 1.5, 3, 0, 360)),
            "continued-cone" => (BrepPrimitives.CreateCone(Frame3d.Identity, 2, 3, 2), BrepPrimitives.CreateCone(end, 3, 4, 2)),
            _ => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2), BrepPrimitives.CreateCylinder(end, 3, 4)),
        };
        if (reverseRims)
            second = ReverseAndRetimeClosedRims(second);
        var native = await CurvatureSampleReference.Read();
        var geometry = native[$"boolean-face-selection-{shape}"];
        var topology = native[$"boolean-result-topology-{shape}"];
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var result = CombineThroughRecord(first, second, operations[i]);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(relativeTolerance: 1e-9),
                result.GetVolume(relativeTolerance: 1e-9)], geometry.AsSpan(3 * i, 3).ToArray(), 2e-7);
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
            if (operations[i] != BrepBooleanOperation.Union)
                continue;
            await CheckContinuedWall(result);
            if (shape == "continued-annulus")
            {
                var mesh = BrepTessellator.Tessellate(BrepConverter.ToRecord(result), new BrepTessellationOptions(.02));
                var measured = HollowCylinderTests.MeasureMesh(mesh);
                await Assert.That(measured.OpenEdges).IsEqualTo(0);
                await Assert.That(measured.InvalidEdges).IsEqualTo(0);
                await Assert.That(measured.Euler).IsEqualTo(0);
                await Assert.That(measured.Volume).IsEqualTo(geometry[2]).Within(.03 * geometry[2]);
            }
        }

        var swapped = CombineThroughRecord(second, first, BrepBooleanOperation.Union);
        await SurfaceControlNetEditTests.CheckValues([swapped.Faces.Length, swapped.GetSurfaceArea(relativeTolerance: 1e-9),
            swapped.GetVolume(relativeTolerance: 1e-9)], geometry.AsSpan(0, 3).ToArray(), 2e-7);
        await CheckContinuedWall(swapped);

        async Task CheckContinuedWall(Brep result)
        {
            var check = result.CheckBrep(BrepValidationLevel.Full);
            if (!check.IsValid)
                throw new InvalidOperationException($"Invalid continued wall. {string.Join(", ", check.Findings)}.");
            await Assert.That(result.Vertices.ToArray().Any(vertex => Math.Abs(vertex.Point.Z - 2) < 1e-12)).IsFalse();
            var seams = Enumerable.Range(0, result.Edges.Length).Select(i => new BrepEdgeId(i))
                .Where(id => result.GetEdge(id).StartVertex != result.GetEdge(id).EndVertex).ToArray();
            await Assert.That(seams.Length).IsEqualTo(shape == "continued-annulus" ? 2 : 1);
            foreach (var seam in seams)
            {
                var uses = result.GetRadialEdgeUses(seam).ToArray();
                await Assert.That(uses.Length).IsEqualTo(2);
                await Assert.That(uses[0].Face).IsEqualTo(uses[1].Face);
            }
        }
    }

    [Test]
    [Arguments("cylinder-frustum-rim", false)]
    [Arguments("cylinder-frustum-rim", true)]
    [Arguments("joined-frusta-rim", false)]
    [Arguments("coincident-cylinder", false)]
    [Arguments("coincident-annulus", false)]
    public async Task Should_compare_coincident_spline_boundaries_and_sew_certified_curved_rims(string shape, bool reverseRims)
    {
        var end = Frame3d.Identity.Translate(new(0, 0, 2));
        var first = shape switch
        {
            "joined-frusta-rim" => BrepPrimitives.CreateCone(Frame3d.Identity, 2, 3, 2),
            "coincident-annulus" => BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 2, 1.5, 3, 0, 360),
            _ => BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2),
        };
        var other = shape switch
        {
            "coincident-cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 2),
            "coincident-annulus" => BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 2, 1.5, 3, 0, 360),
            _ => BrepPrimitives.CreateCone(end, 3, 1.5, 4),
        };
        if (reverseRims)
            other = ReverseAndRetimeClosedRims(other);
        var native = await CurvatureSampleReference.Read();
        var geometry = native[$"boolean-face-selection-{shape}"];
        var topology = native[$"boolean-result-topology-{shape}"];
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var result = CombineThroughRecord(first, other, operations[i]);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(relativeTolerance: 1e-9),
                result.GetVolume(relativeTolerance: 1e-9)], geometry.AsSpan(3 * i, 3).ToArray(), 2e-7);
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
            await Assert.That(result.CheckTopology()).IsEmpty();
            if (operations[i] != BrepBooleanOperation.Union || shape.StartsWith("coincident-", StringComparison.Ordinal))
                continue;
            var check = result.CheckBrep(BrepValidationLevel.Full);
            if (!check.IsValid)
                throw new InvalidOperationException($"Invalid curved interface union. {string.Join(", ", check.Findings)}. " +
                    $"Trim details {string.Join(", ", check.Findings.Where(finding => finding.Occurrence.HasValue)
                        .Select(finding => result.CheckEdgeTrim(finding.Occurrence!.Value).Issues))}.");
            var contact = result.ClassifyPoint(new(0, 0, 2));
            await Assert.That(contact.Region.HasValue).IsTrue();
            await Assert.That(result.GetRegion(contact.Region!.Value).IsExterior).IsFalse();
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_one_boundary_for_independently_authored_coincident_solids(bool reverseEdges)
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
        var other = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
        if (reverseEdges)
            other = ReverseAndRetimeEdges(other);
        var native = await CurvatureSampleReference.Read();
        var quantities = native["boolean-face-selection-coincident-copy"];
        var topology = native["boolean-result-topology-coincident-copy"];
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var result = CombineThroughRecord(first, other, operations[i]);
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(), result.GetVolume()],
                quantities.AsSpan(3 * i, 3).ToArray(), 1e-8);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_remove_the_complete_opposed_interface_and_clean_only_coplanar_seams(bool reverseEdges, bool shear)
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
        var other = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4, 0, 0)), 3, 5, 6);
        if (reverseEdges)
            other = ReverseAndRetimeEdges(other);
        if (shear)
            other = other.Transform(new(new(0, -2, 0), new(1, .5, 0), new(0, 1, 0), new(0, 0, 1)));
        var native = await CurvatureSampleReference.Read();
        var key = shear ? "coincident-sheared-interface" : "coincident-interface";
        var quantities = native[$"boolean-face-selection-{key}"];
        var topology = native[$"boolean-result-topology-{key}"];
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var result = CombineThroughRecord(first, other, operations[i]);
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(), result.GetVolume()],
                quantities.AsSpan(3 * i, 3).ToArray(), 1e-8);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
            await Assert.That(result.CheckTopology()).IsEmpty();
            if (operations[i] == BrepBooleanOperation.Union)
            {
                await Assert.That(result.IsManifoldSolid).IsTrue();
                var check = result.CheckBrep(BrepValidationLevel.Full);
                if (!check.IsValid)
                    throw new InvalidOperationException($"Invalid joined solid. {string.Join(", ", check.Findings)}.");
                var contact = result.ClassifyPoint(new(4, 2.5, 3));
                await Assert.That(contact.Region.HasValue).IsTrue();
                await Assert.That(result.GetRegion(contact.Region!.Value).IsVoid).IsFalse();
            }
        }
        if (reverseEdges)
        {
            var swapped = CombineThroughRecord(other, first, BrepBooleanOperation.Union);
            await Assert.That(swapped.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await SurfaceControlNetEditTests.CheckValues([swapped.Faces.Length, swapped.GetSurfaceArea(), swapped.GetVolume()],
                quantities.AsSpan(0, 3).ToArray(), 1e-8);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_split_and_join_only_the_overlapping_interface_cells(bool inset)
    {
        var first = inset ? BrepPrimitives.CreateBox(Frame3d.Identity, 4, 8, 8) : BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
        var other = inset ? BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4, 2, 2)), 3, 4, 4)
            : BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4, 2, 1)), 3, 5, 6);
        var key = inset ? "coincident-inset-interface" : "coincident-partial-interface";
        var native = await CurvatureSampleReference.Read();
        var observations = native[$"boolean-face-selection-{key}"];
        var topology = native[$"boolean-result-topology-{key}"];
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var result = CombineThroughRecord(first, other, operations[i]);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(), result.GetVolume()],
                observations.AsSpan(3 * i, 3).ToArray(), 1e-8);
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
            if (operations[i] != BrepBooleanOperation.Union)
                continue;
            var check = result.CheckBrep(BrepValidationLevel.Full);
            if (!check.IsValid)
                throw new InvalidOperationException($"Invalid partial interface union. {string.Join(", ", check.Findings)}.");
            var contact = result.ClassifyPoint(new(4, 3, 3));
            await Assert.That(contact.Region.HasValue).IsTrue();
            await Assert.That(result.GetRegion(contact.Region!.Value).IsVoid).IsFalse();
            if (inset)
                await Assert.That(result.Faces.ToArray().Count(face => face.Loops.Length == 2)).IsEqualTo(1);
        }
    }

    [Test]
    [Arguments("crossing")]
    [Arguments("recess")]
    [Arguments("opposed")]
    public async Task Should_partition_coplanar_and_transverse_sections_in_one_manifold_operation(string shape)
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
        if (shape == "opposed")
            first = Brep.Boolean(first, BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4, 3, 0)), 4, 2, 6),
                BrepBooleanOperation.Union);
        var other = shape switch
        {
            "recess" => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 1, 2)), 2, 2, 4),
            "opposed" => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4, 1, .5)), 3, 3, 5),
            _ => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(2, 3, 0)), 6, 4, 6),
        };
        var key = $"coincident-mixed-{shape}";
        var native = await CurvatureSampleReference.Read();
        var geometry = native[$"boolean-face-selection-{key}"];
        var topology = native[$"boolean-result-topology-{key}"];
        var operations = new[] { BrepBooleanOperation.Union, BrepBooleanOperation.Intersection, BrepBooleanOperation.Difference };
        for (var i = 0; i < operations.Length; i++)
        {
            var result = CombineThroughRecord(first, other, operations[i]);
            var census = result.GetMaterialCensus();
            await SurfaceControlNetEditTests.CheckValues([result.Faces.Length, result.GetSurfaceArea(), result.GetVolume()],
                geometry.AsSpan(3 * i, 3).ToArray(), 1e-8);
            await SurfaceControlNetEditTests.CheckValues([result.Vertices.Length, result.Edges.Length, census.SolidCount, census.VoidCount],
                topology.AsSpan(4 * i, 4).ToArray(), 0);
            await Assert.That(result.IsManifoldSolid).IsTrue();
            var check = result.CheckBrep(BrepValidationLevel.Full);
            if (!check.IsValid)
                throw new InvalidOperationException($"Invalid {key} {operations[i]}. {string.Join(", ", check.Findings)}.");
            if (shape == "recess" && operations[i] == BrepBooleanOperation.Difference)
            {
                var pit = result.ClassifyPoint(new(2, 2, 4));
                await Assert.That(pit.Region.HasValue).IsTrue();
                await Assert.That(result.GetRegion(pit.Region!.Value).IsExterior).IsTrue();
                await Assert.That(result.Faces.ToArray().Count(face => face.Loops.Length == 2)).IsEqualTo(1);
            }
            if (shape == "opposed")
            {
                var atFormerInterface = result.ClassifyPoint(new(4, 2, 3));
                if (operations[i] == BrepBooleanOperation.Difference)
                    await Assert.That(atFormerInterface.Location).IsEqualTo(BrepPointLocation.Face);
                else
                {
                    await Assert.That(atFormerInterface.Region.HasValue).IsTrue();
                    await Assert.That(result.GetRegion(atFormerInterface.Region!.Value).IsExterior)
                        .IsEqualTo(operations[i] == BrepBooleanOperation.Intersection);
                }
            }
        }
    }

    [Test]
    public async Task Should_keep_empty_results_usable_and_reject_out_of_scope_operations()
    {
        var first = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
        var noMaterial = Brep.Boolean(first, first, BrepBooleanOperation.Difference);
        var record = BrepConverter.ToRecord(noMaterial);
        record.ValidateTopology();
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(0d);
        await Assert.That(ReferenceEquals(Brep.Boolean(first, noMaterial, BrepBooleanOperation.Union), first)).IsTrue();
        await Assert.That(ReferenceEquals(Brep.Boolean(first, noMaterial, BrepBooleanOperation.Difference), first)).IsTrue();
        await Assert.That(Brep.Boolean(noMaterial, first, BrepBooleanOperation.Intersection).Faces.IsEmpty).IsTrue();
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 5);
        await Assert.That(() => Brep.Boolean(first, sheet, BrepBooleanOperation.Union)).Throws<NotSupportedException>();
        await Assert.That(() => Brep.Boolean(first, first, (BrepBooleanOperation)100)).Throws<ArgumentOutOfRangeException>();
        using var cancel = new CancellationTokenSource();
        cancel.Cancel();
        await Assert.That(() => Brep.Boolean(first, first, BrepBooleanOperation.Union, cancellationToken: cancel.Token))
            .Throws<OperationCanceledException>();
    }

    private static Brep CombineThroughRecord(Brep first, Brep second, BrepBooleanOperation operation) =>
        BrepConverter.ToKernel(BrepOperations.Boolean(BrepConverter.ToRecord(first), BrepConverter.ToRecord(second), operation),
            validateTopology: true);

    private static Brep ReverseAndRetimeEdges(Brep body)
    {
        var interval = new ParameterInterval(-2, 4);
        var edges = body.Edges.ToArray();
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var curve = ((LineSegment3d)edge.Curve).ToBSplineCurve().Reverse().Reparameterize(interval);
            edges[i] = edge with { Curve = curve, Interval = interval, StartVertex = edge.EndVertex, EndVertex = edge.StartVertex };
        }
        var loops = body.Loops.ToArray();
        for (var i = 0; i < loops.Length; i++)
        {
            var uses = loops[i].Edges.ToArray();
            for (var j = 0; j < uses.Length; j++)
            {
                var use = uses[j];
                var uv = ((LineSegment3d)use.ParameterCurve).ToBSplineCurve().Reverse().Reparameterize(interval);
                uses[j] = use with { IsReversed = !use.IsReversed, ParameterCurve = uv };
            }
            loops[i] = new(uses);
        }
        return new(edges: edges, vertices: body.Vertices.ToArray(), loops: loops, faces: body.Faces.ToArray(),
            shells: body.Shells.ToArray(), regions: body.Regions.ToArray(), tolerance: body.Tolerance);
    }

    private static Brep ReverseAndRetimeClosedRims(Brep body)
    {
        var interval = new ParameterInterval(-2, 4);
        var edges = body.Edges.ToArray();
        var reversed = new HashSet<BrepEdgeId>();
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            if (edge.StartVertex != edge.EndVertex || edge.Curve is not BSplineCurve spline)
                continue;
            reversed.Add(new(i));
            edges[i] = edge with { Curve = spline.Extract(edge.Interval).Reverse().Reparameterize(interval), Interval = interval };
        }
        var loops = body.Loops.ToArray();
        for (var i = 0; i < loops.Length; i++)
        {
            var trims = Enumerable.Range(0, loops[i].TrimCount).Select(loops[i].GetTrim).ToArray();
            for (var j = 0; j < trims.Length; j++)
            {
                var trim = trims[j];
                if (trim.Edge is not { } edge || !reversed.Contains(edge))
                    continue;
                var curve = trim.ParameterCurve;
                var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), 0);
                trims[j] = trim with { IsReversed = !trim.IsReversed, ParameterCurve = spline.Reverse().Reparameterize(interval) };
            }
            loops[i] = new(trims, loops[i].Vertex);
        }
        return new(edges: edges, vertices: body.Vertices.ToArray(), loops: loops, faces: body.Faces.ToArray(),
            shells: body.Shells.ToArray(), regions: body.Regions.ToArray(), tolerance: body.Tolerance);
    }
}
