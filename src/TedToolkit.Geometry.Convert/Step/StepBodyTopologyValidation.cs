// Adapts the mapped body validation in SolidCore step-export/src/validate.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

/// <summary>The missing part of a mapped STEP body.</summary>
public enum StepBodyTopologyIssueKind
{
    /// <summary>The body has no shells.</summary>
    NoShells,
    /// <summary>A shell use refers to a missing face.</summary>
    MissingFace,
    /// <summary>A face refers to a missing loop.</summary>
    MissingLoop,
    /// <summary>A face loop refers to a missing edge.</summary>
    MissingLoopEdge,
    /// <summary>A vertex loop or a singular trim refers to a missing vertex.</summary>
    MissingLoopVertex,
    /// <summary>An edge has an absent or out-of-range endpoint.</summary>
    MissingEdgeEndpoint,
}

/// <summary>A missing topology link in a mapped STEP body.</summary>
/// <param name="Kind">The missing link or entity.</param>
/// <param name="OwnerIndex">The zero-based shell, face, or edge index, according to the kind.</param>
/// <param name="ReferencedIndex">The missing table index when present. An edge with two invalid endpoints reports the first.</param>
/// <param name="FaceEntityId">The original STEP face ID for a face-loop issue, when available.</param>
public readonly record struct StepBodyTopologyIssue(StepBodyTopologyIssueKind Kind, int? OwnerIndex, int? ReferencedIndex,
    ulong? FaceEntityId);

public sealed partial record StepImportedBody
{
    /// <summary>Checks shell face uses, face bounds, and edge endpoints in a mapped STEP body.</summary>
    /// <returns>Issues in shell, face-loop, then edge order, with original face IDs when available.</returns>
    /// <remarks>Coordinates already use millimeters. The check can be used after editing the imported record.
    /// <see cref="BrepRecord.ValidateTopology()"/> also checks loop closure and shell and region incidence.</remarks>
    /// <exception cref="ArgumentException">The body or one of the checked tables is uninitialized.</exception>
    public ImmutableArray<StepBodyTopologyIssue> FindTopologyIssues()
    {
        var record = Record;
        if (record is null || record.Shells.IsDefault || record.Faces.IsDefault || record.Loops.IsDefault ||
            record.Edges.IsDefault || record.Vertices.IsDefault)
            throw new ArgumentException("The mapped body requires initialized topology tables.");

        var issues = ImmutableArray.CreateBuilder<StepBodyTopologyIssue>();
        if (record.Shells.IsEmpty)
            issues.Add(new(StepBodyTopologyIssueKind.NoShells, null, null, null));
        for (var i = 0; i < record.Shells.Length; i++)
        {
            var shell = record.Shells[i];
            if (shell is null || shell.Faces.IsDefault)
                throw new ArgumentException("A shell requires an initialized face-use table.");
            foreach (var use in shell.Faces)
                if ((uint)use.Face >= (uint)record.Faces.Length || record.Faces[use.Face] is null)
                    issues.Add(new(StepBodyTopologyIssueKind.MissingFace, i, use.Face, null));
        }
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var face = record.Faces[i];
            if (face is null)
                continue;
            if (face.Loops.IsDefault)
                throw new ArgumentException("A face requires an initialized loop table.");
            ulong? origin = !FaceOrigins.IsDefault && i < FaceOrigins.Length ? FaceOrigins[i] : null;
            foreach (var loopIndex in face.Loops)
            {
                if ((uint)loopIndex >= (uint)record.Loops.Length || record.Loops[loopIndex] is not { } loop)
                {
                    issues.Add(new(StepBodyTopologyIssueKind.MissingLoop, i, loopIndex, origin));
                    continue;
                }
                if (loop.Vertex is { } vertex && MissingVertex(vertex))
                    issues.Add(new(StepBodyTopologyIssueKind.MissingLoopVertex, i, vertex, origin));
                if (loop.Trims.IsDefault)
                    throw new ArgumentException("A loop requires an initialized trim table.");
                foreach (var trim in loop.Trims)
                {
                    if (trim is null)
                        throw new ArgumentException("A loop contains an uninitialized trim.");
                    if (trim.Edge is { } edge && ((uint)edge >= (uint)record.Edges.Length || record.Edges[edge] is null))
                        issues.Add(new(StepBodyTopologyIssueKind.MissingLoopEdge, i, edge, origin));
                    if (trim.SingularVertex is { } pole && MissingVertex(pole))
                        issues.Add(new(StepBodyTopologyIssueKind.MissingLoopVertex, i, pole, origin));
                }
            }
        }
        for (var i = 0; i < record.Edges.Length; i++)
        {
            var edge = record.Edges[i];
            if (edge is null)
                continue;
            if (MissingVertex(edge.StartVertex))
                issues.Add(new(StepBodyTopologyIssueKind.MissingEdgeEndpoint, i, edge.StartVertex, null));
            else if (MissingVertex(edge.EndVertex))
                issues.Add(new(StepBodyTopologyIssueKind.MissingEdgeEndpoint, i, edge.EndVertex, null));
        }
        return issues.ToImmutable();

        bool MissingVertex(int? index) => index is not { } i || (uint)i >= (uint)record.Vertices.Length || record.Vertices[i] is null;
    }
}
