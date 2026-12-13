// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SmObject::Notify and the Context callbacks in solidcore/src/geom/{object,context}.rs.

namespace TedToolkit.Geometry;

/// <summary>A kernel object's type code and identity within its notification domain.</summary>
public readonly record struct KernelObjectReference(long TypeCode, ulong Key);

/// <summary>The operation reported by a topology or geometry object.</summary>
public enum KernelNotifyOperation
{
    /// <summary>A topology object was added to a B-rep.</summary>
    AddToBrep = 0,
    /// <summary>A topology object was split in a B-rep.</summary>
    SplitInBrep = 1,
    /// <summary>Two topology objects were merged in a B-rep.</summary>
    MergeInBrep = 2,
    /// <summary>A boundary was added to a target without splitting it.</summary>
    TrimNoSplitInBrep = 3,
    /// <summary>Objects of two B-reps were found coincident.</summary>
    Coincident = 4,
    /// <summary>A topology object was removed from its B-rep.</summary>
    RemoveFromBrep = 5,
    /// <summary>A topology object's geometry changed.</summary>
    ChangeGeometry = 6,
    /// <summary>A geometry object's owner changed.</summary>
    ChangeOwner = 7,
    /// <summary>An object was constructed.</summary>
    Construction = 8,
    /// <summary>An object was copied.</summary>
    Copy = 9,
    /// <summary>An object is about to be edited.</summary>
    PreEdit = 10,
    /// <summary>An object was edited.</summary>
    PostEdit = 11,
    /// <summary>A geometry object was split.</summary>
    Split = 12,
    /// <summary>Two geometry objects were merged.</summary>
    Merge = 13,
    /// <summary>A Boolean combined regions from two B-reps.</summary>
    RegionPropagation = 14,
    /// <summary>An object is being deleted.</summary>
    Destruction = 15,
    /// <summary>An unspecified operation.</summary>
    Unknown = 16,
}

/// <summary>Receives the notifications issued within a modeling context.</summary>
public interface IKernelNotifyCallback
{
    /// <summary>Observes an operation on the caller with up to three associated objects.</summary>
    /// <returns>The observer's status. The issuing object continues dispatch regardless of this value.</returns>
    bool Execute(KernelNotifyOperation operation, KernelObjectReference caller, KernelObjectReference? data1,
        KernelObjectReference? data2, KernelObjectReference? data3);

    /// <summary>Records an object's owner for subsequent notifications. A null owner clears the link.</summary>
    void OwnerLink(ulong objectKey, KernelObjectReference? owner) { }
}

public sealed partial class KernelGeometryContext
{
    /// <summary>Gets or sets the application observer for this context.</summary>
    public IKernelNotifyCallback? UserNotifyCallback { get; set; }

    /// <summary>Gets or sets the system observer for this context.</summary>
    public IKernelNotifyCallback? SystemNotifyCallback { get; set; }
}

/// <summary>Reports changes through the context attached to an object.</summary>
public static class KernelObjectNotifications
{
    /// <summary>Reports an object operation to the application observer and then to the system observer.</summary>
    public static void Notify(KernelGeometryContext? context, KernelNotifyOperation operation, KernelObjectReference caller,
        KernelObjectReference? data1 = null, KernelObjectReference? data2 = null, KernelObjectReference? data3 = null)
    {
        if (context is null)
            return;
        if (!Enum.IsDefined(operation))
            throw new ArgumentOutOfRangeException(nameof(operation));
        context.UserNotifyCallback?.Execute(operation, caller, data1, data2, data3);
        context.SystemNotifyCallback?.Execute(operation, caller, data1, data2, data3);
    }

    /// <summary>Passes the current owner link to the observers before the object issues its next notification.</summary>
    public static void ReportOwnerLink(KernelGeometryContext? context, ulong objectKey, KernelObjectReference? owner)
    {
        context?.UserNotifyCallback?.OwnerLink(objectKey, owner);
        context?.SystemNotifyCallback?.OwnerLink(objectKey, owner);
    }
}
