// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/backend/tsplines.rs::{plain,spline} and
// solidcore-nurbs/src/tspline/tests.rs::t_mesh to the managed SurfaceRecord discriminator.

using System.Text.Json;
using System.Text.Json.Serialization;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplinePortableWeightTests
{
    private static readonly JsonSerializerOptions Strict = new()
    {
        UnmappedMemberHandling = JsonUnmappedMemberHandling.Disallow,
    };

    /// <summary>Checks the short row, chart and nonunit weights through JSON and subsequent exact completion.</summary>
    [Test]
    public async Task Should_keep_the_weighted_junction_until_the_caller_requests_a_tensor_surface()
    {
        // The middle row ends at column 1. Different U and V stations expose
        // swapped charts; the missing (2,1) crossing lies between weights 2 and 6.
        var original = new TSplineSurface3d(1, 1, [10, 12, 14], [-3, 1, 5],
            [new(true, 0, 0, 2), new(true, 1, 0, 2), new(true, 2, 0, 2),
             new(false, 0, 0, 2), new(false, 1, 0, 1), new(false, 2, 0, 2)],
            [default, new(1, 0, 0), new(2, 0, -2), new(0, 1, 0), new(1, 1, 0),
             new(0, 2, 0), new(1, 2, 0), new(2, 2, 4)], [1, 1, 2, 1, 1, 1, 1, 6]);
        var json = JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(original), Strict);
        var portable = JsonSerializer.Deserialize<SurfaceRecord>(json, Strict) as TSplineSurfaceRecord ??
            throw new InvalidOperationException("The T-spline discriminator was lost.");
        portable.ValidateStructure();
        await Assert.That(portable.Runs[4]).IsEqualTo(new TSplineRunRecord(false, 1, 0, 1));
        await Assert.That(portable.Controls.Length).IsEqualTo(8);
        await Assert.That(portable.Controls[2]).IsEqualTo(new Coordinate3(2, 0, -2));
        await Assert.That(portable.Weights.SequenceEqual(new double[] { 1, 1, 2, 1, 1, 1, 1, 6 })).IsTrue();
        var cage = (TSplineSurface3d)SurfaceConverter.ToKernel(portable);
        await Assert.That(cage.IsRegular).IsFalse();
        await Assert.That(cage.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(10, -3, 14, 5));
        await Assert.That(JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(cage), Strict)).IsEqualTo(json);

        // At the missing crossing, half of each homogeneous control sums to (8,6,10,4).
        var tensor = SurfaceOperations.ToSplineSurface(portable);
        await Assert.That(tensor.Controls.Length).IsEqualTo(9);
        await Assert.That(tensor.Weights[7]).IsEqualTo(4d);
        await Assert.That(tensor.Controls[7]).IsEqualTo(new Coordinate3(2, 1.5, 2.5));
        var support = (BSplineSurface)SurfaceConverter.ToKernel(tensor);
        await Assert.That(support.Evaluate(14, 1)).IsEqualTo(new Point3d(2, 1.5, 2.5));
        await Assert.That(cage.Evaluate(13, 2).OffsetFrom(support.Evaluate(13, 2)).Length).IsLessThan(1e-12);
    }

    /// <summary>Distinguishes strict JSON member rejection from a structurally invalid weight array.</summary>
    [Test]
    public async Task Should_reject_an_unknown_grid_field_or_a_weightless_vertex()
    {
        var flat = TSplineSurface3d.CreateFlat(8, 6, 1, 1, 1);
        var record = (TSplineSurfaceRecord)SurfaceConverter.ToRecord(flat);
        var wire = JsonSerializer.SerializeToNode<SurfaceRecord>(record, Strict) ??
            throw new InvalidOperationException("Missing surface record.");
        await Assert.That(wire["$type"]?.GetValue<string>()).IsEqualTo("tSpline");
        wire["UnknownRun"] = true;
        await Assert.That(() => JsonSerializer.Deserialize<SurfaceRecord>(wire.ToJsonString(), Strict)).Throws<JsonException>();
        var bad = record with { Weights = record.Weights.SetItem(1, 0d) };
        await Assert.That(() => bad.ValidateStructure()).Throws<ArgumentException>();
        await Assert.That(() => SurfaceOperations.ToSplineSurface(bad)).Throws<ArgumentException>();
    }
}
