// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts selected-body dispatch and retry ordering in solidcore-ops/src/bead.rs.

using System.Collections.Immutable;
using System.Runtime.InteropServices;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Identifies the stage that refused a batch of selected planar weld joints.</summary>
public enum WeldBeadJointBatchRefusal
{
    /// <summary>The batch succeeded.</summary>
    None,
    /// <summary>A body, selection, index, leg, or sagitta was invalid.</summary>
    InvalidInput,
    /// <summary>The same edge was selected more than once on its body.</summary>
    DuplicateEdge,
    /// <summary>Two selected edges on the same body meet at a vertex.</summary>
    SharedEndpoint,
    /// <summary>A joint lacks a supported edge or face pair, or the planar bead construction refused it.</summary>
    JointGeometry,
    /// <summary>The detached beads of a body could not be proved spatially separate.</summary>
    UnprovedSeparation,
    /// <summary>The detached geometry did not form the expected closed material components.</summary>
    Assembly,
}

/// <summary>Represents a batch refusal and the source selection that caused it, when available.</summary>
/// <param name="Reason">The stage that refused the batch.</param>
/// <param name="BodyIndex">The affected body in the source list, if known.</param>
/// <param name="JointIndex">The affected selection in the authored joint list, if known.</param>
/// <param name="JointFailure">The planar joint details and any fit, if available.</param>
public readonly record struct WeldBeadJointBatchFailure(WeldBeadJointBatchRefusal Reason, int? BodyIndex = null,
    int? JointIndex = null, BrepPlanarWeldFailure JointFailure = default);

public static partial class WeldBeadOperations
{
    private const double MaximumJointLeg = 1e6;

    /// <summary>Lays square-ended planar weld beads along selected whole edges of portable source bodies.</summary>
    /// <param name="bodies">The distinct source records. The operation leaves each record intact.</param>
    /// <param name="joints">One or more selected straight edges, each with two planar incident faces and legs in (0, 1e6].</param>
    /// <param name="sagitta">The common signed profile height over the toe chord, in model units.</param>
    /// <param name="beads">One detached body per selected source, in source order, or an empty array on refusal.</param>
    /// <param name="failure">The refusal and any available leg or sagitta fit in source indexing.</param>
    /// <param name="cancellationToken">Cancels preparation, grouping, or publication of the results.</param>
    /// <returns>True when every selected joint and detached body can be built.</returns>
    /// <remarks>Each detached body has a material component per selected joint, in joint order.
    /// Joints sharing a vertex and beads without disjoint support enclosures are refused.
    /// A sagitta suggestion is the smallest available magnitude, and a retry also checks bead separation.</remarks>
    /// <exception cref="ArgumentException">A selected source record fails strict B-rep conversion.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryCreatePlanarWeldBeadsForJoints(ReadOnlySpan<BrepRecord> bodies, ReadOnlySpan<WeldBeadJointRecord> joints,
        double sagitta, out ImmutableArray<BrepRecord> beads, out WeldBeadJointBatchFailure failure,
        CancellationToken cancellationToken = default)
    {
        beads = [];
        failure = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (joints.IsEmpty || !double.IsFinite(sagitta))
        {
            failure = new(WeldBeadJointBatchRefusal.InvalidInput);
            return false;
        }

        var distinct = new HashSet<BrepRecord>(ReferenceEqualityComparer.Instance);
        for (var i = 0; i < bodies.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (bodies[i] is not { } body || !distinct.Add(body))
            {
                failure = new(WeldBeadJointBatchRefusal.InvalidInput, i);
                return false;
            }
        }

        var byBody = new List<int>?[bodies.Length];
        for (var i = 0; i < joints.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var joint = joints[i];
            if ((uint)joint.BodyIndex >= (uint)bodies.Length || !IsWeldLegSize(joint.FirstLeg) ||
                !IsWeldLegSize(joint.SecondLeg) || joint.FirstSupport.HasValue != joint.SecondSupport.HasValue)
            {
                failure = new(WeldBeadJointBatchRefusal.InvalidInput, joint.BodyIndex, i);
                return false;
            }
            (byBody[joint.BodyIndex] ??= []).Add(i);
        }

        var staged = ImmutableArray.CreateBuilder<BrepRecord>();
        var smallestSagittaFit = double.PositiveInfinity;
        WeldBeadJointBatchFailure sagittaRefusal = default;
        for (var bodyIndex = 0; bodyIndex < bodies.Length; bodyIndex++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (byBody[bodyIndex] is not { } indices)
                continue;
            var source = BrepConverter.ToKernel(bodies[bodyIndex], validateTopology: true);
            if (!ValidateSelectedWeldJoints(source, joints, indices, cancellationToken, out failure))
                return false;

            var parts = new List<Brep>(indices.Count);
            foreach (var index in indices)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var joint = joints[index];
                var edge = new BrepEdgeId(joint.EdgeIndex);
                var first = joint.FirstSupport is { } support ? new BrepFaceId(support) : (BrepFaceId?)null;
                var legs = ChamferSize.FromSetbacks(joint.FirstLeg, joint.SecondLeg);
                if (!source.TryCreatePlanarWeldBeads(edge, legs, sagitta, [], out var built, out var local, first))
                {
                    var refusal = new WeldBeadJointBatchFailure(WeldBeadJointBatchRefusal.JointGeometry, bodyIndex, index, local);
                    if (local.Construction.SectionFailure is not
                            { Reason: WeldBeadSectionRefusal.FaceContact, SuggestedMagnitude: double fit } ||
                        !(fit > 0 && double.IsFinite(fit)))
                    {
                        failure = refusal;
                        return false;
                    }
                    if (fit < smallestSagittaFit)
                    {
                        smallestSagittaFit = fit;
                        sagittaRefusal = refusal;
                    }
                    continue;
                }
                if (built.Length != 1 || !built[0].IsManifoldSolid || built[0].GetMaterialCensus() != (1, 0))
                {
                    failure = new(WeldBeadJointBatchRefusal.Assembly, bodyIndex, index);
                    return false;
                }
                parts.Add(built[0]);
            }
            if (parts.Count != indices.Count)
                continue;
            if (!AreWeldPartsSeparated(parts, cancellationToken))
            {
                failure = new(WeldBeadJointBatchRefusal.UnprovedSeparation, bodyIndex);
                return false;
            }
            var detached = BrepStitcher.Compose(CollectionsMarshal.AsSpan(parts), preserveRadialOrder: true);
            if (!detached.IsManifoldSolid || detached.GetMaterialCensus() != (parts.Count, 0) ||
                detached.CheckTopology(cancellationToken).Length != 0)
            {
                failure = new(WeldBeadJointBatchRefusal.Assembly, bodyIndex);
                return false;
            }
            staged.Add(BrepConverter.ToRecordWithRadialUses(detached));
        }

        cancellationToken.ThrowIfCancellationRequested();
        if (sagittaRefusal.Reason != WeldBeadJointBatchRefusal.None)
        {
            failure = sagittaRefusal;
            return false;
        }
        beads = staged.ToImmutable();
        return true;
    }

    private static bool IsWeldLegSize(double size) => size > 0 && size <= MaximumJointLeg;

    private static bool ValidateSelectedWeldJoints(Brep source, ReadOnlySpan<WeldBeadJointRecord> joints, List<int> indices,
        CancellationToken cancellationToken, out WeldBeadJointBatchFailure failure)
    {
        failure = default;
        var edges = new HashSet<int>();
        int? repeated = null;
        foreach (var index in indices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var joint = joints[index];
            var faceCount = (uint)source.Faces.Length;
            if ((uint)joint.EdgeIndex >= (uint)source.Edges.Length ||
                joint.FirstSupport is { } first && (uint)first >= faceCount ||
                joint.SecondSupport is { } second && (uint)second >= faceCount)
            {
                failure = new(WeldBeadJointBatchRefusal.InvalidInput, joint.BodyIndex, index);
                return false;
            }
            if (!edges.Add(joint.EdgeIndex) && repeated is null)
                repeated = index;
        }
        if (repeated is { } duplicate)
        {
            failure = new(WeldBeadJointBatchRefusal.DuplicateEdge, joints[duplicate].BodyIndex, duplicate);
            return false;
        }

        var vertices = new HashSet<BrepVertexId>();
        foreach (var index in indices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var joint = joints[index];
            var id = new BrepEdgeId(joint.EdgeIndex);
            var edge = source.GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
            {
                failure = new(WeldBeadJointBatchRefusal.JointGeometry, joint.BodyIndex, index, new(BrepPlanarWeldRefusal.CurvedJoint));
                return false;
            }
            if (!vertices.Add(start) || !vertices.Add(end))
            {
                failure = new(WeldBeadJointBatchRefusal.SharedEndpoint, joint.BodyIndex, index);
                return false;
            }
            var uses = source.GetRadialEdgeUses(id);
            if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
                joint.FirstSupport is { } first && joint.SecondSupport is { } second &&
                (uses[0].Face.Index, uses[1].Face.Index) != (first, second) &&
                (uses[1].Face.Index, uses[0].Face.Index) != (first, second))
            {
                failure = new(WeldBeadJointBatchRefusal.JointGeometry, joint.BodyIndex, index, new(BrepPlanarWeldRefusal.FacePair));
                return false;
            }
        }
        return true;
    }

    private static bool AreWeldPartsSeparated(List<Brep> parts, CancellationToken cancellationToken)
    {
        if (parts.Count == 1)
            return true;
        var bounds = new Bounds3d[parts.Count];
        for (var i = 0; i < parts.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var extent = Bounds3d.Empty;
            foreach (var face in parts[i].Faces)
                extent = extent.Union(face.Surface.GetControlNetBounds());

            // The supported sweeps have positive weights. Their entire face nets bound the solids.
            if (extent.IsInitial)
                return false;
            // These are model coordinates, including values reserved by parameter intervals.
            var tolerance = parts[i].Tolerance;
            var low = extent.Min;
            var high = extent.Max;
            var min = new Point3d(Math.BitDecrement(low.X - tolerance), Math.BitDecrement(low.Y - tolerance),
                Math.BitDecrement(low.Z - tolerance));
            var max = new Point3d(Math.BitIncrement(high.X + tolerance), Math.BitIncrement(high.Y + tolerance),
                Math.BitIncrement(high.Z + tolerance));
            if (!min.IsFinite || !max.IsFinite)
                return false;
            bounds[i] = new(min, max);
            for (var j = 0; j < i; j++)
                if (!bounds[i].IsDisjointFrom(bounds[j]))
                    return false;
        }
        return true;
    }
}
