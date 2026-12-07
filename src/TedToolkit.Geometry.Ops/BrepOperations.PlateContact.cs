using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>The two portable plates and the tab and slot plan that produced them.</summary>
/// <param name="TabPlate">The plate with the accepted tabs joined.</param>
/// <param name="ReceivingPlate">The plate with the corresponding slots cut.</param>
/// <param name="Plan">The geometry and individual decisions used for both operations.</param>
public sealed record TabSlotJointCutRecords(BrepRecord TabPlate, BrepRecord ReceivingPlate, TabSlotJointPlan Plan);

public static partial class BrepOperations
{
    /// <summary>Finds the planar positive-area touch of two portable plate bodies.</summary>
    /// <param name="tabPlate">The body whose footprint is being read.</param>
    /// <param name="receiving">The solid receiving the contact.</param>
    /// <param name="plane">The outward oriented plane of the receiving face.</param>
    /// <param name="tolerance">The positive finite model-space contact tolerance.</param>
    /// <param name="contact">The footprint and plate thickness classification on success.</param>
    /// <param name="cancellationToken">Cancels face and profile traversal.</param>
    /// <returns>True when a pair of planar body faces touch over a positive area.</returns>
    /// <inheritdoc cref="Brep.TryGetPlateTouch" path="/exception"/>
    public static bool TryGetPlateTouch(BrepRecord tabPlate, BrepRecord receiving, Plane3d plane, double tolerance,
        [NotNullWhen(true)] out PlateTouchContact? contact, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(tabPlate).TryGetPlateTouch(BrepConverter.ToKernel(receiving), plane, tolerance,
            out contact, cancellationToken);

    /// <summary>Plans a tab and slot joint between touching or overlapping portable plate bodies.</summary>
    /// <param name="tabPlate">The body on which tabs will be added.</param>
    /// <param name="receiving">The body in which slots will be cut.</param>
    /// <param name="plane">The outward oriented receiving plane.</param>
    /// <param name="specification">The layout, clearances and tool dimensions.</param>
    /// <param name="tolerance">The positive finite model-space tolerance.</param>
    /// <param name="plan">The joint plan on success.</param>
    /// <param name="cancellationToken">Cancels face and profile traversal.</param>
    /// <returns>True when the contact defines a tab and slot joint.</returns>
    /// <inheritdoc cref="Brep.TryPlanTabSlotJoint" path="/exception"/>
    public static bool TryPlanTabSlotJoint(BrepRecord tabPlate, BrepRecord receiving, Plane3d plane,
        TabSlotSpecification specification, double tolerance, [NotNullWhen(true)] out TabSlotJointPlan? plan,
        CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(tabPlate).TryPlanTabSlotJoint(BrepConverter.ToKernel(receiving), plane, specification,
            tolerance, out plan, cancellationToken);

    /// <summary>Creates portable plate records with the accepted tabs joined and their slots cut.</summary>
    /// <param name="tabPlate">The original plate receiving the added tabs.</param>
    /// <param name="receiving">The original plate receiving the slot cuts.</param>
    /// <param name="plane">The outward oriented receiving plane.</param>
    /// <param name="specification">The layout, clearances and tool dimensions.</param>
    /// <param name="tolerance">The positive finite model-space tolerance.</param>
    /// <param name="result">The two resulting plates and their plan on success.</param>
    /// <param name="cancellationToken">Cancels contact, planning and Boolean operations.</param>
    /// <returns>True when the contact defines a joint and its eligible Boolean operations succeed.</returns>
    /// <inheritdoc cref="Brep.TryCutTabSlotJoint" path="/exception"/>
    public static bool TryCutTabSlotJoint(BrepRecord tabPlate, BrepRecord receiving, Plane3d plane,
        TabSlotSpecification specification, double tolerance, [NotNullWhen(true)] out TabSlotJointCutRecords? result,
        CancellationToken cancellationToken = default)
    {
        result = null;
        if (!BrepConverter.ToKernel(tabPlate).TryCutTabSlotJoint(BrepConverter.ToKernel(receiving), plane, specification,
                tolerance, out var cut, cancellationToken))
            return false;
        result = new(BrepConverter.ToRecord(cut.TabPlate), BrepConverter.ToRecord(cut.ReceivingPlate), cut.Plan);
        return true;
    }

    /// <summary>Plans a group of proposed plate joints from portable records.</summary>
    /// <param name="plates">The plate records in the order used by the requests.</param>
    /// <param name="requests">The respective planes and specifications in conflict priority order.</param>
    /// <param name="tolerance">The positive finite geometric tolerance.</param>
    /// <param name="cancellationToken">Cancels conversion and joint planning.</param>
    /// <returns>The group plans, skipped requests and per-plate tool face counts.</returns>
    public static TabSlotJointGroupPlan PlanTabSlotJoints(ReadOnlySpan<BrepRecord> plates,
        ReadOnlySpan<TabSlotJointRequest> requests, double tolerance, CancellationToken cancellationToken = default)
    {
        var bodies = new Brep[plates.Length];
        for (var i = 0; i < bodies.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bodies[i] = BrepConverter.ToKernel(plates[i]);
        }
        return TabSlotPlanner.PlanJoints(bodies, requests, tolerance, cancellationToken);
    }

    /// <summary>Diagnoses a plate pair against candidate receiving planes from portable records.</summary>
    /// <param name="tab">The tab plate record.</param>
    /// <param name="receiving">The receiving plate record.</param>
    /// <param name="planes">The outward receiving planes in selection order.</param>
    /// <param name="tolerance">The positive finite contact tolerance in model units.</param>
    /// <param name="near">The optional finite position used to choose among multiple contacts.</param>
    /// <param name="cancellationToken">Cancels conversion and contact selection.</param>
    /// <returns>The selected plane or the diagnostic for an inadmissible or ambiguous pair.</returns>
    public static PlatePairSelection SelectPlatePair(BrepRecord tab, BrepRecord receiving, ReadOnlySpan<Plane3d> planes,
        double tolerance, Point3d? near = null, CancellationToken cancellationToken = default) =>
        BrepConverter.ToKernel(tab).SelectPlatePair(BrepConverter.ToKernel(receiving), planes, tolerance, near, cancellationToken);
}
