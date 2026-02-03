#r "nuget: MathNet.Numerics"
open MathNet.Numerics.LinearAlgebra

module DualNumber =

    // -------------------------------------------------------------------------
    // Dual type
    // -------------------------------------------------------------------------

    type Dual =
        { value: float
          derivative: float }

    // -------------------------------------------------------------------------
    // Constructors
    // -------------------------------------------------------------------------

    let newDual value derivative =
        { value = value; derivative = derivative }

    let constant value =
        { value = value; derivative = 0.0 }

    let variable value =
        { value = value; derivative = 1.0 }

    // -------------------------------------------------------------------------
    // Arithmetic
    // -------------------------------------------------------------------------

    let add a b =
        { value = a.value + b.value
          derivative = a.derivative + b.derivative }

    let sub a b =
        { value = a.value - b.value
          derivative = a.derivative - b.derivative }

    let mul a b =
        { value = a.value * b.value
          derivative = a.value * b.derivative + a.derivative * b.value }

    let div a b =
        if b.value = 0.0 then
            invalidArg "b" "division by zero"
        let denom = b.value * b.value
        { value = a.value / b.value
          derivative =
              (a.derivative * b.value - a.value * b.derivative) / denom }

    let neg a =
        { value = -a.value
          derivative = -a.derivative }

    // -------------------------------------------------------------------------
    // Elementary functions
    // -------------------------------------------------------------------------

    let sinD x =
        { value = sin x.value
          derivative = x.derivative * cos x.value }

    let cosD x =
        { value = cos x.value
          derivative = -x.derivative * sin x.value }

    let tanD x =
        let c = cos x.value
        { value = tan x.value
          derivative = x.derivative / (c * c) }

    let expD x =
        let e = exp x.value
        { value = e
          derivative = e * x.derivative }

    let lnD x =
        if x.value <= 0.0 then
            invalidArg "x" "log of non-positive value"
        { value = log x.value
          derivative = x.derivative / x.value }

    let powf x n =
        if n = 0.0 then constant 1.0
        else
            { value = x.value ** n
              derivative = n * (x.value ** (n - 1.0)) * x.derivative }

    let sqrtD x =
        if x.value < 0.0 then
            invalidArg "x" "sqrt of negative value"
        let s = sqrt x.value
        { value = s
          derivative = x.derivative / (2.0 * s) }

    let absD x =
        if x.value >= 0.0 then x else neg x

    let atan2D y x =
        let denom = x.value * x.value + y.value * y.value
        { value = atan2 y.value x.value
          derivative =
              (x.value * y.derivative - y.value * x.derivative) / denom }

    // -------------------------------------------------------------------------
    // Jacobian (forward-mode)
    // -------------------------------------------------------------------------

    let jacobian (f: Dual[] -> Dual[]) (inputs: Dual[]) =
        if inputs.Length = 0 then
            Error "inputs is empty"
        else
            let values = inputs |> Array.map (fun d -> d.value)

            let testOut = f (values |> Array.map constant)
            if testOut.Length = 0 then
                Error "f returned an empty vector"
            else
                let m = testOut.Length
                let n = values.Length
                let result = Array.init m (fun _ -> Array.zeroCreate<float> n)

                for j in 0 .. n - 1 do
                    let perturbed =
                        Array.init n (fun i ->
                            newDual values[i] (if i = j then 1.0 else 0.0))

                    let outputs = f perturbed
                    for i in 0 .. m - 1 do
                        result[i][j] <- outputs[i].derivative

                Ok result
    
    let string_jacobian (jacobian: array<array<float>>) (column_labels: string[]) (row_labels: string[]) =
        let rows = jacobian.Length
        let cols = if rows > 0 then jacobian[0].Length else 0
        
        let lines = System.Collections.Generic.List<string>()
        
        // Print header
        lines.Add(sprintf "\nJacobian matrix (%d rows x %d cols):" rows cols)
        lines.Add(String.replicate (max 80 (cols * 8 + 25)) "=")
        
        // Print column headers
        let header_parts = [
            yield sprintf "%-25s" ""
            for j in 0 .. cols - 1 do
                let label = if j < column_labels.Length then column_labels[j] else sprintf "Col%d" j
                let short_label = if label.Length > 8 then label.Substring(0, 8) else label
                yield sprintf " %8s" short_label
        ]
        lines.Add(String.concat "" header_parts)
        lines.Add(String.replicate (max 80 (cols * 8 + 25)) "-")
        
        // Print rows
        for i in 0 .. rows - 1 do
            let row_label = if i < row_labels.Length then row_labels[i] else sprintf "Row%d" i
            let short_row_label = if row_label.Length > 25 then row_label.Substring(0, 25) else row_label
            let row_parts = [
                yield sprintf "%-25s" short_row_label
                for j in 0 .. cols - 1 do
                    let value = jacobian[i][j]
                    yield sprintf " %8.4f" value
            ]
            lines.Add(String.concat "" row_parts)
        
        String.concat "\n" lines

module DualQuaternion =

    open DualNumber

    // -------------------------------------------------------------------------
    // Quaternion type
    // -------------------------------------------------------------------------

    type Quaternion =
        { w: Dual
          x: Dual
          y: Dual
          z: Dual }

    // -------------------------------------------------------------------------
    // Constructors
    // -------------------------------------------------------------------------

    let newQuat w x y z =
        { w = w; x = x; y = y; z = z }

    let identity =
        { w = constant 1.0
          x = constant 0.0
          y = constant 0.0
          z = constant 0.0 }

    // -------------------------------------------------------------------------
    // Basic operations
    // -------------------------------------------------------------------------

    let conjugate q =
        { w = q.w
          x = neg q.x
          y = neg q.y
          z = neg q.z }

    let normalize q =
        let normSq =
            add
                (add (mul q.w q.w) (mul q.x q.x))
                (add (mul q.y q.y) (mul q.z q.z))

        let norm = sqrtD normSq
        if norm.value = 0.0 then
            invalidArg "q" "Quaternion.normalize: zero norm"

        { w = div q.w norm
          x = div q.x norm
          y = div q.y norm
          z = div q.z norm }

    let multiply a b =
        { w =
            sub
                (sub (sub (mul a.w b.w) (mul a.x b.x)) (mul a.y b.y))
                (mul a.z b.z)

          x =
            add
                (add (mul a.w b.x) (mul a.x b.w))
                (sub (mul a.y b.z) (mul a.z b.y))

          y =
            add
                (sub (mul a.w b.y) (mul a.x b.z))
                (add (mul a.y b.w) (mul a.z b.x))

          z =
            add
                (add (mul a.w b.z) (mul a.x b.y))
                (sub (mul a.z b.w) (mul a.y b.x)) }

    // -------------------------------------------------------------------------
    // Vector rotation
    // -------------------------------------------------------------------------

    let cross (a: Dual[]) (b: Dual[]) =
        [|
            sub (mul a[1] b[2]) (mul a[2] b[1])
            sub (mul a[2] b[0]) (mul a[0] b[2])
            sub (mul a[0] b[1]) (mul a[1] b[0])
        |]

    let rotate q (v: Dual[]) =
        let qvec = [| q.x; q.y; q.z |]
        let uv = cross qvec v
        let uuv = cross qvec uv
        let two = constant 2.0

        [|
            add v[0] (mul two (add (mul q.w uv[0]) uuv[0]))
            add v[1] (mul two (add (mul q.w uv[1]) uuv[1]))
            add v[2] (mul two (add (mul q.w uv[2]) uuv[2]))
        |]

    // -------------------------------------------------------------------------
    // Exponential map
    // -------------------------------------------------------------------------

    let exp (tangent: Dual[]) =
        if tangent.Length <> 3 then
            invalidArg "tangent" "exp expects length 3: [rx, ry, rz]"
        let thetaSq =
            add
                (add (mul tangent[0] tangent[0]) (mul tangent[1] tangent[1]))
                (mul tangent[2] tangent[2])

        let theta = sqrtD thetaSq
        let thetaVal = theta.value
        let eps = 1e-10

        let useTaylor = thetaVal * thetaVal < eps

        let real, imagCoeff =
            if useTaylor then
                let t2 = thetaSq.value
                let realVal =
                    1.0 - t2 / 8.0 + (t2 * t2) / 384.0
                let imagVal =
                    0.5 - t2 / 48.0 + (t2 * t2) / 3840.0
                constant realVal, constant imagVal
            else
                let halfTheta = div theta (constant 2.0)
                let real = cosD halfTheta
                let imag =
                    if thetaVal > 0.0 then
                        div (sinD halfTheta) theta
                    else
                        constant 0.0
                real, imag

        { w = real
          x = mul imagCoeff tangent[0]
          y = mul imagCoeff tangent[1]
          z = mul imagCoeff tangent[2] }
        |> normalize

    // -------------------------------------------------------------------------
    // Logarithmic map
    // -------------------------------------------------------------------------

    let log q =
        let qn = normalize q
        let vec = [| qn.x; qn.y; qn.z |]

        let normSq =
            add
                (add (mul vec[0] vec[0]) (mul vec[1] vec[1]))
                (mul vec[2] vec[2])

        let normSqVal = normSq.value
        let wVal = qn.w.value
        let eps = 1e-10
        let useTaylor = normSqVal < eps

        let normSafe =
            if useTaylor then constant 1.0 else sqrtD normSq

        let wSafe =
            if useTaylor then qn.w else constant 1.0

        let wAbs = absD qn.w

        let atanNOverW =
            if useTaylor then
                if wVal < 0.0 then
                    atan2D (neg normSafe) wAbs
                else
                    atan2D normSafe wAbs
            else
                atan2D normSafe wAbs

        let atanFactor =
            if useTaylor then
                let ws = wSafe.value
                let f =
                    2.0 / ws
                    - (2.0 / 3.0) * normSqVal / (ws * ws * ws)
                constant f
            elif abs wVal < eps then
                let sign = if wVal > 0.0 then 1.0 else -1.0
                constant (sign * System.Math.PI / normSafe.value)
            else
                div (mul (constant 2.0) atanNOverW) normSafe

        [|
            mul atanFactor vec[0]
            mul atanFactor vec[1]
            mul atanFactor vec[2]
        |]
    
    let fromAxisAngle (axis: float * float * float) (angle: Dual) =
        let ax, ay, az = axis
        
        // Normalize the axis
        let axisNorm = sqrt (ax * ax + ay * ay + az * az)
        if axisNorm = 0.0 then
            invalidArg "axis" "fromAxisAngle: zero-length axis"
        
        let normalizedAx = ax / axisNorm
        let normalizedAy = ay / axisNorm
        let normalizedAz = az / axisNorm
        
        // Compute half angle
        let halfAngle = div angle (constant 2.0)
        
        // Compute quaternion components
        // q = [cos(θ/2), sin(θ/2) * axis]
        let w = cosD halfAngle
        let sinHalf = sinD halfAngle
        let x = mul sinHalf (constant normalizedAx)
        let y = mul sinHalf (constant normalizedAy)
        let z = mul sinHalf (constant normalizedAz)
        
        newQuat w x y z

    let print_quaternion (q: Quaternion) =
        sprintf "w: %.3f, x: %.3f, y: %.3f, z: %.3f" q.w.value q.x.value q.y.value q.z.value

module DualTranslation =

    open DualNumber

    // -------------------------------------------------------------------------
    // Translation type
    // -------------------------------------------------------------------------

    type Translation =
        { x: Dual
          y: Dual
          z: Dual }

    // -------------------------------------------------------------------------
    // Constructors
    // -------------------------------------------------------------------------

    let newTranslation x y z =
        { x = x; y = y; z = z }

    // Same as newTranslation (mirrors your Rust `make`)
    let make x y z =
        { x = x; y = y; z = z }

    let fromArray (values: float[]) =
        if values.Length <> 3 then
            invalidArg "values" "fromArray expects an array of length 3"
        { x = constant values[0]
          y = constant values[1]
          z = constant values[2] }

    let zero =
        { x = constant 0.0
          y = constant 0.0
          z = constant 0.0 }

    // -------------------------------------------------------------------------
    // Conversions
    // -------------------------------------------------------------------------

    let toArray (t: Translation) : Dual[] =
        [| t.x; t.y; t.z |]

    // -------------------------------------------------------------------------
    // Operations
    // -------------------------------------------------------------------------

    let addTranslation (a: Translation) (b: Translation) =
        { x = add a.x b.x
          y = add a.y b.y
          z = add a.z b.z }
    
    let print_translation (t: Translation) =
        sprintf "x: %.3f, y: %.3f, z: %.3f" t.x.value t.y.value t.z.value
    
    let fromAxisDisplacement (axis: float * float * float) (displacement: float) =
        let ax, ay, az = axis
        
        // Normalize the axis
        let axisNorm = sqrt (ax * ax + ay * ay + az * az)
        if axisNorm = 0.0 then
            invalidArg "axis" "fromAxisDisplacement: zero-length axis"
        
        let normalizedAx = ax / axisNorm
        let normalizedAy = ay / axisNorm
        let normalizedAz = az / axisNorm
        
        // Scale the normalized axis by the displacement
        let tx = normalizedAx * displacement
        let ty = normalizedAy * displacement
        let tz = normalizedAz * displacement
        
        // Create translation with Dual numbers
        newTranslation (constant tx) (constant ty) (constant tz)


module DualRigidTransform =

    open DualNumber
    open DualQuaternion
    open DualTranslation

    // -------------------------------------------------------------------------
    // Type
    // -------------------------------------------------------------------------

    type RigidTransform =
        { rotation: Quaternion
          translation: Translation }
    
    type TangentType =
        | RX
        | RY
        | RZ
        | TX
        | TY
        | TZ

    // -------------------------------------------------------------------------
    // Constructors
    // -------------------------------------------------------------------------

    let newRigidTransform rotation translation =
        { rotation = rotation; translation = translation }

    let identity =
        { rotation = DualQuaternion.identity
          translation = DualTranslation.zero }

    let fromRotation rotation =
        { rotation = rotation
          translation = DualTranslation.zero }

    let fromTranslation translation =
        { rotation = DualQuaternion.identity
          translation = translation }

    let fromTangent (tangent: Dual[]) =
        if tangent.Length <> 6 then
            invalidArg "tangent" "fromTangent expects length 6: [tx,ty,tz, rx,ry,rz]"
        let tr = DualTranslation.newTranslation tangent[0] tangent[1] tangent[2]
        let rot = DualQuaternion.exp [| tangent[3]; tangent[4]; tangent[5] |]
        { rotation = rot; translation = tr }

    // Same as fromTangent (mirrors your Rust exp(&[Dual;6]))
    let exp (tangent: Dual[]) =
        fromTangent tangent

    // -------------------------------------------------------------------------
    // Core ops
    // -------------------------------------------------------------------------

    let compose (a: RigidTransform) (b: RigidTransform) =
        // combined rotation
        let combinedRot =
            DualQuaternion.multiply a.rotation b.rotation
            |> DualQuaternion.normalize

        // rotate b.translation by a.rotation, then add a.translation
        let bt = DualTranslation.toArray b.translation
        let rotated = DualQuaternion.rotate a.rotation bt

        let combinedTr =
            DualTranslation.newTranslation
                (add a.translation.x rotated[0])
                (add a.translation.y rotated[1])
                (add a.translation.z rotated[2])

        { rotation = combinedRot
          translation = combinedTr }
    
    let compose_i a b = compose b a

    let apply (t: RigidTransform) (point: Dual[]) =
        if point.Length <> 3 then
            invalidArg "point" "apply expects length 3"
        let rotated = DualQuaternion.rotate t.rotation point
        [|
            add rotated[0] t.translation.x
            add rotated[1] t.translation.y
            add rotated[2] t.translation.z
        |]

    let log (t: RigidTransform) =
        let omega = DualQuaternion.log t.rotation          // length 3
        let v = DualTranslation.toArray t.translation      // length 3
        [| v[0]; v[1]; v[2]; omega[0]; omega[1]; omega[2] |]

    let inverse (t: RigidTransform) =
        let invRot = DualQuaternion.conjugate t.rotation

        let negTr =
            [|
                neg t.translation.x
                neg t.translation.y
                neg t.translation.z
            |]

        let rotated = DualQuaternion.rotate invRot negTr

        { rotation = invRot
          translation = DualTranslation.newTranslation rotated[0] rotated[1] rotated[2] }

    // -------------------------------------------------------------------------
    // Error / means
    // -------------------------------------------------------------------------

    /// Returns [dx, dy, dz, rx, ry, rz] as Dual values.
    let error_between (a: RigidTransform) (b: RigidTransform) =
        // translation error (a - b)
        let at = DualTranslation.toArray a.translation
        let bt = DualTranslation.toArray b.translation
        let dx = sub at[0] bt[0]
        let dy = sub at[1] bt[1]
        let dz = sub at[2] bt[2]

        // relative rotation error
        // To match translation convention (a - b), we compute rotation from b to a
        // rel_rotation = a.rotation * b.rotation.conjugate() (rotation from b to a)
        let relRot =
            DualQuaternion.multiply a.rotation (DualQuaternion.conjugate b.rotation)

        let rotErr = DualQuaternion.log relRot

        [| dx; dy; dz; rotErr[0]; rotErr[1]; rotErr[2] |]

    let mean_rigid_transform (transforms: RigidTransform[]) =
        if transforms.Length = 0 then
            invalidArg "transforms" "Cannot average zero transforms"

        // sum logs
        let sum = Array.init 6 (fun _ -> constant 0.0)

        for t in transforms do
            let l = log t
            for i in 0 .. 5 do
                sum[i] <- add sum[i] l[i]

        // mean = sum / N
        let n = constant (1.0 / float transforms.Length)
        let mean =
            [|
                mul sum[0] n
                mul sum[1] n
                mul sum[2] n
                mul sum[3] n
                mul sum[4] n
                mul sum[5] n
            |]

        exp mean

    let mean_rigid_transform_iterative (transforms: RigidTransform[]) (iterations: int) =
        if transforms.Length = 0 then
            invalidArg "transforms" "transforms must be non-empty"
        if iterations < 0 then
            invalidArg "iterations" "iterations must be >= 0"

        // Start at first transform (same as Rust)
        let mutable mean = transforms[0]

        for _k in 1 .. iterations do
            let sum = Array.init 6 (fun _ -> constant 0.0)

            for t in transforms do
                // delta = mean^{-1} ∘ t
                let delta = compose (inverse mean) t
                let l = log delta
                for i in 0 .. 5 do
                    sum[i] <- add sum[i] l[i]

            // average
            let n = constant (1.0 / float transforms.Length)
            for i in 0 .. 5 do
                sum[i] <- mul sum[i] n

            // update: mean = mean ∘ exp(sum)
            mean <- compose mean (exp sum)

        mean
    
    let print_rigid_transform (tfm: RigidTransform) =
        sprintf "tx: %.3f, ty: %.3f, tz: %.3f, rx: %.3f, ry: %.3f, rz: %.3f" tfm.translation.x.value tfm.translation.y.value tfm.translation.z.value tfm.rotation.x.value tfm.rotation.y.value tfm.rotation.z.value

module model =
    type Identifier = string

    type NodeId = int

    type VarId = int
    type VarIndex = int

    type OperationType=
        | OneDofRotOp of float * float * float * VarId
        | TwoDofRotOp of VarId * VarId
        | ThreeDofRotOp of VarId * VarId * VarId
        | OneDofTransOp of float * float * float * VarId
        | TwoDofTransOp of VarId * VarId
        | ThreeDofTransOp of VarId * VarId * VarId
    
    type ConstraintType =
        | OneDofRotConstraint of float * float * float 
        | TwoDofRotConstraint
        | ThreeDofRotConstraint
        | OneDofTransConstraint of float * float * float
        | TwoDofTransConstraint
        | ThreeDofTransConstraint

    type ConstraintStatus =
        | Fixed 
        | Passive of ConstraintType
        | Active of ConstraintType * InputType

    and InputType =
        | OneDofInput of float
        | TwoDofInput of float * float
        | ThreeDofInput of float * float * float
    
    type Node =
        | Position of NodeId * NodeId list
        | Operation of OperationType * NodeId


    type System = { 
        nodes: Node list
        nodeNames: Map<NodeId,string>
        varNames: Map<VarId,string>
    }

    // -------------------------
    // Define the differnetiability beauty
    // -------------------------
    
    type SolverValues<'ValuesType> = ('ValuesType * float)[]
    type SolverJacobian = float[][]
    type SolverOutput<'ValuesType> = SolverValues<'ValuesType> * SolverJacobian

    // useful for output
    type OutputId =
        | VarType of VarId
        | PositionType of NodeId * TangentType
    
    and TangentType =
        | RX
        | RY
        | RZ
        | TX
        | TY
        | TZ

    type Solver<'ValuesType> = SolverValues<'ValuesType> -> SolverOutput<'ValuesType>

module gradient_solver =

    open DualNumber
    open DualQuaternion
    open DualTranslation
    open DualRigidTransform
    open model

    // -----------------------------------------------------------------
    // Index maps
    // -----------------------------------------------------------------

    /// Collect all VarIds referenced by operations in the system.
    let collect_all_var_ids (system: System) : VarId list =
        system.nodes
        |> List.collect (fun n ->
            match n with
            | Operation (op, _) ->
                match op with
                | OneDofRotOp (_, _, _, v)
                | OneDofTransOp (_, _, _, v) -> [v]
                | TwoDofRotOp (a, b)
                | TwoDofTransOp (a, b) -> [a; b]
                | ThreeDofRotOp (a, b, c)
                | ThreeDofTransOp (a, b, c) -> [a; b; c]
            | _ -> [])
        |> List.distinct

    /// Map each Position node index to a consecutive position index.
    /// Node 0 is assumed to be the origin (identity transform) and is
    /// excluded — it gets no solver variables.
    let build_position_node_map (system: System) : Map<NodeId, int> =
        system.nodes
        |> List.indexed
        |> List.choose (fun (idx, n) ->
            match n with
            | Position _ when idx > 0 -> Some idx
            | _ -> None)
        |> List.mapi (fun posIdx nodeId -> nodeId, posIdx)
        |> Map.ofList

    // -----------------------------------------------------------------
    // Value lookup: constants baked in, variables from x
    // -----------------------------------------------------------------

    let private normalize3 (x, y, z) =
        let n = sqrt (x * x + y * y + z * z)
        if n < 1e-10 then (1.0, 0.0, 0.0)
        else (x / n, y / n, z / n)

    /// Look up a VarId: if it's in the constant map, return a constant Dual.
    /// Otherwise, index into the variable array x.
    let private get_value
        (constantMap: Map<VarId, float>)
        (varMap: Map<VarId, int>)
        (x: Dual[])
        (varId: VarId)
        : Dual =
        match Map.tryFind varId constantMap with
        | Some v -> constant v
        | None ->
            match Map.tryFind varId varMap with
            | Some idx -> x[idx]
            | None -> failwith (sprintf "VarId %d not in constants or variables" varId)

    // -----------------------------------------------------------------
    // Evaluate operations into rigid transforms
    // -----------------------------------------------------------------

    let eval_op (getValue: VarId -> Dual) (op: OperationType) : RigidTransform =
        match op with
        | OneDofRotOp (ax, ay, az, varId) ->
            let mag = getValue varId
            let nx, ny, nz = normalize3 (ax, ay, az)
            fromRotation (DualQuaternion.exp [| mul (constant nx) mag
                                                mul (constant ny) mag
                                                mul (constant nz) mag |])
        | TwoDofRotOp (a, b) ->
            fromRotation (DualQuaternion.exp [| getValue a; getValue b; constant 0.0 |])
        | ThreeDofRotOp (a, b, c) ->
            fromRotation (DualQuaternion.exp [| getValue a; getValue b; getValue c |])
        | OneDofTransOp (ax, ay, az, varId) ->
            let mag = getValue varId
            let nx, ny, nz = normalize3 (ax, ay, az)
            fromTranslation (DualTranslation.newTranslation
                (mul (constant nx) mag) (mul (constant ny) mag) (mul (constant nz) mag))
        | TwoDofTransOp (a, b) ->
            fromTranslation (DualTranslation.newTranslation (getValue a) (getValue b) (constant 0.0))
        | ThreeDofTransOp (a, b, c) ->
            fromTranslation (DualTranslation.newTranslation (getValue a) (getValue b) (getValue c))

    // -----------------------------------------------------------------
    // Operation chains
    // -----------------------------------------------------------------

    /// Walk backwards from a node to its starting Position node,
    /// collecting operation nodes along the way.
    /// Returns (startPositionNode, [ops in forward order]).
    let build_chain (system: System) (nodeId: NodeId) : NodeId * NodeId list =
        let nodes = system.nodes |> List.toArray
        let rec walk nid acc =
            match nodes[nid] with
            | Position _ -> nid, acc  // acc is already in correct order (prepending while walking back)
            | Operation (_, prev) -> walk prev (nid :: acc)
        walk nodeId []

    /// Apply a chain: start from the position node's transform, then
    /// compose each operation in sequence.
    let apply_chain
        (nodes: Node[])
        (getValue: VarId -> Dual)
        (getPosition: NodeId -> RigidTransform)
        (startNode: NodeId, opNodes: NodeId list)
        : RigidTransform =
        opNodes |> List.fold (fun acc opNodeId ->
            match nodes[opNodeId] with
            | Operation (op, _) -> compose acc (eval_op getValue op)
            | _ -> acc
        ) (getPosition startNode)

    // -----------------------------------------------------------------
    // Residual function
    // -----------------------------------------------------------------

    /// Build the residual function. Constants are baked in; the returned
    /// function takes only the unknowns: [var_values...; position_tangents...].
    let make_residual_fn (system: System) (constants: SolverValues<VarId>) : Dual[] -> Dual[] =
        let nodes = system.nodes |> List.toArray
        let constantMap = constants |> Array.map (fun (vid, v) -> vid, v) |> Map.ofArray
        let posMap = build_position_node_map system

        // Variable map: all VarIds NOT in constants, mapped to consecutive indices
        let varMap =
            collect_all_var_ids system
            |> List.filter (fun vid -> not (Map.containsKey vid constantMap))
            |> List.mapi (fun i vid -> vid, i)
            |> Map.ofList

        let numVars = varMap.Count

        // Pre-compute chains for every node
        let chains = nodes |> Array.mapi (fun i _ -> build_chain system i)

        fun (x: Dual[]) ->
            let getValue = get_value constantMap varMap x

            let getPosition (nodeId: NodeId) : RigidTransform =
                match Map.tryFind nodeId posMap with
                | Some posIdx ->
                    let offset = numVars + posIdx * 6
                    fromTangent [| x[offset]; x[offset+1]; x[offset+2];
                                   x[offset+3]; x[offset+4]; x[offset+5] |]
                | None -> identity  // origin node — fixed at identity

            nodes
            |> Array.indexed
            |> Array.collect (fun (idx, node) ->
                match node with
                | Position (_, prevIds) ->
                    let transforms =
                        prevIds
                        |> List.map (fun prevId ->
                            apply_chain nodes getValue getPosition chains[prevId])

                    let selfTfm = getPosition idx
                    let allTransforms = Array.ofList (selfTfm :: transforms)

                    if allTransforms.Length <= 1 then [||]
                    else
                        let meanTfm = mean_rigid_transform allTransforms
                        allTransforms
                        |> Array.collect (fun t -> error_between t meanTfm)
                | Operation _ -> [||])

    /// Build a residual function parameterized by both x and c.
    /// c is ordered according to constantVars.
    let make_residual_fn_param (system: System) (constantVars: VarId[]) : Dual[] -> Dual[] -> Dual[] =
        let nodes = system.nodes |> List.toArray
        let posMap = build_position_node_map system
        let constantIndexMap =
            constantVars
            |> Array.mapi (fun i vid -> vid, i)
            |> Map.ofArray

        let varMap =
            collect_all_var_ids system
            |> List.filter (fun vid -> not (Map.containsKey vid constantIndexMap))
            |> List.mapi (fun i vid -> vid, i)
            |> Map.ofList

        let numVars = varMap.Count
        let chains = nodes |> Array.mapi (fun i _ -> build_chain system i)

        fun (x: Dual[]) (c: Dual[]) ->
            let getValue (varId: VarId) : Dual =
                match Map.tryFind varId constantIndexMap with
                | Some idx -> c[idx]
                | None ->
                    match Map.tryFind varId varMap with
                    | Some idx -> x[idx]
                    | None -> failwith (sprintf "VarId %d not in constants or variables" varId)

            let getPosition (nodeId: NodeId) : RigidTransform =
                match Map.tryFind nodeId posMap with
                | Some posIdx ->
                    let offset = numVars + posIdx * 6
                    fromTangent [| x[offset]; x[offset+1]; x[offset+2];
                                   x[offset+3]; x[offset+4]; x[offset+5] |]
                | None -> identity

            nodes
            |> Array.indexed
            |> Array.collect (fun (idx, node) ->
                match node with
                | Position (_, prevIds) ->
                    let transforms =
                        prevIds
                        |> List.map (fun prevId ->
                            apply_chain nodes getValue getPosition chains[prevId])

                    let selfTfm = getPosition idx
                    let allTransforms = Array.ofList (selfTfm :: transforms)

                    if allTransforms.Length <= 1 then [||]
                    else
                        let meanTfm = mean_rigid_transform allTransforms
                        allTransforms
                        |> Array.collect (fun t -> error_between t meanTfm)
                | Operation _ -> [||])

    // -----------------------------------------------------------------
    // Gauss-Newton / Levenberg-Marquardt solver
    // -----------------------------------------------------------------

    type SolverConfig = {
        maxSteps: int
        maxRetries: int
        gradTol: float
        stepTol: float
        lamInit: float
        lamDown: float
        lamUp: float
        residualTol: float
    }

    let defaultConfig = {
        maxSteps = 40
        maxRetries = 6
        gradTol = 1e-10
        stepTol = 1e-8
        lamInit = 1e-2
        lamDown = 0.5
        lamUp = 2.0
        residualTol = 1e-6
    }

    let private wrapAngle v =
        let pi = System.Math.PI
        let v' = v + pi - 2.0 * pi * floor ((v + pi) / (2.0 * pi))
        v' - pi

    let private loss (residual: Dual[]) =
        residual |> Array.sumBy (fun d -> d.value * d.value)

    /// Solve the system. Returns (values, converged).
    /// `values` has length numVars + numPositionNodes * 6.
    /// All variables are free to move (origin is excluded from the state).
    let solve
        (residualFn: Dual[] -> Dual[])
        (initialValues: float[])
        (config: SolverConfig)
        : float[] * bool =

        let n = initialValues.Length
        let mutable x = Array.copy initialValues
        let mutable lam = config.lamInit
        let mutable converged = false

        for _step in 0 .. config.maxSteps - 1 do
            if not converged then
                let dualX = x |> Array.map constant
                let r = residualFn dualX

                if r.Length = 0 then
                    converged <- true
                else
                    let jResult = jacobian residualFn dualX
                    match jResult with
                    | Error msg -> failwith msg
                    | Ok j ->
                        let m = r.Length

                        // J^T J and J^T r
                        let jtj = Array.init n (fun i -> Array.init n (fun jj ->
                            let mutable s = 0.0
                            for k in 0 .. m - 1 do s <- s + j[k][i] * j[k][jj]
                            s))
                        let jtr = Array.init n (fun i ->
                            let mutable s = 0.0
                            for k in 0 .. m - 1 do s <- s + j[k][i] * r[k].value
                            s)

                        let gradNorm = jtr |> Array.sumBy (fun v -> v * v) |> sqrt
                        if gradNorm < config.gradTol then
                            converged <- true
                        else
                            let mutable stepTaken = false
                            let mutable lamTry = lam
                            let mutable retries = 0
                            while not stepTaken && retries < config.maxRetries do
                                // H = J^T J + λ I
                                let h = jtj |> Array.mapi (fun i row ->
                                    row |> Array.mapi (fun jj v ->
                                        if i = jj then v + lamTry else v))

                                // Solve H * delta = J^T r  via MathNet
                                let hMat = Matrix<double>.Build.DenseOfRowArrays(h)
                                let rVec = Vector<double>.Build.DenseOfArray(jtr)
                                let delta = hMat.Solve(rVec).ToArray()

                                let xTrial = Array.init n (fun i ->
                                    wrapAngle (x[i] - delta[i]))

                                let rTrial = residualFn (xTrial |> Array.map constant)
                                let lossTrial = loss rTrial
                                let lossCurrent = loss r

                                if System.Double.IsFinite lossTrial && lossTrial < lossCurrent then
                                    x <- xTrial
                                    lam <- lamTry * config.lamDown
                                    stepTaken <- true
                                    let deltaNorm = delta |> Array.sumBy (fun v -> v * v) |> sqrt
                                    if deltaNorm < config.stepTol then converged <- true
                                else
                                    lamTry <- lamTry * config.lamUp

                                retries <- retries + 1

                            if not stepTaken then converged <- true // stuck

        let finalLoss = loss (residualFn (x |> Array.map constant))
        x, (converged && finalLoss <= config.residualTol)

    // -----------------------------------------------------------------
    // Convenience: solve a System
    // -----------------------------------------------------------------

    /// Build zero initial values for all unknowns.
    let build_initial_values (system: System) (constants: SolverValues<VarId>) =
        let constantSet = constants |> Array.map fst |> Set.ofArray
        let numVars =
            collect_all_var_ids system
            |> List.filter (fun vid -> not (Set.contains vid constantSet))
            |> List.length
        let numPosNodes = (build_position_node_map system).Count
        Array.zeroCreate (numVars + numPosNodes * 6)

    // /// Solve a system end-to-end: build residual, defaults, run solver.
    // let solve_system (system: System) (constants: SolverValues<VarId>) =
    //     let residualFn = make_residual_fn system constants
    //     let initValues = build_initial_values system constants
    //     solve residualFn initValues defaultConfig

    /// Solve and return full Jacobian dx/dc.
    let solve_system_with_jacobian (system: System) (constants: SolverValues<VarId>) : SolverOutput<OutputId> =
        let constantVars = constants |> Array.map fst
        let residualParam = make_residual_fn_param system constantVars
        let constantDuals = constants |> Array.map (fun (_, v) -> constant v)

        let residualX (x: Dual[]) = residualParam x constantDuals
        let initValues = build_initial_values system constants
        let xSolved, _ = solve residualX initValues defaultConfig

        let dualXSolved = xSolved |> Array.map constant
        let jx =
            match jacobian residualX dualXSolved with
            | Ok j -> j
            | Error msg -> failwith msg

        let residualC (c: Dual[]) = residualParam dualXSolved c
        let jc =
            match jacobian residualC constantDuals with
            | Ok j -> j
            | Error msg -> failwith msg

        let jxMat = Matrix<float>.Build.DenseOfRowArrays(jx)
        let jcMat = Matrix<float>.Build.DenseOfRowArrays(jc)
        let dxdcMat = jxMat.Svd(true).Solve(jcMat * -1.0)

        let constantSet = constantVars |> Set.ofArray
        let varIds =
            collect_all_var_ids system
            |> List.filter (fun vid -> not (Set.contains vid constantSet))

        let posMap = build_position_node_map system
        let posNodesByIndex =
            posMap
            |> Map.toList
            |> List.sortBy snd
            |> List.map fst

        let tangentOrder = [ TX; TY; TZ; RX; RY; RZ ]

        let outputIds =
            [|
                for vid in varIds do
                    yield VarType vid
                for nodeId in posNodesByIndex do
                    for t in tangentOrder do
                        yield PositionType (nodeId, t)
            |]

        let values =
            Array.zip outputIds xSolved
        values, dxdcMat.ToRowArrays()

module testing_pipeline =

    open DualNumber
    open DualQuaternion
    open DualRigidTransform
    open model

    // Now to the actual problem at hand

    // This will be an iterative solver to find the values of unknown variables
    // and extend the output with constants (identity Jacobian rows).
    let value_solver (system: System) (constants: SolverValues<VarId>) : SolverOutput<OutputId> =
        let values, dxdc = gradient_solver.solve_system_with_jacobian system constants
        let constOutputs =
            constants
            |> Array.map (fun (vid, v) -> VarType vid, v)

        let dxdc_extended =
            let nConsts = constants.Length
            let identity =
                Array.init nConsts (fun i ->
                    Array.init nConsts (fun j -> if i = j then 1.0 else 0.0))
            Array.append dxdc identity

        Array.append values constOutputs, dxdc_extended
    
    
    // This will provide us with the positions given the values of all the variables
    // Output is world translation per node (TX..TZ), rotations set to 0 for consistency.
    let position_provider (system: System) (input: SolverValues<OutputId>) : SolverOutput<NodeId * TangentType> =
        let ids = input |> Array.map fst
        let values = input |> Array.map snd
        let idIndex =
            ids
            |> Array.mapi (fun i id -> id, i)
            |> Map.ofArray

        let tangentOrder = [ TX; TY; TZ; RX; RY; RZ ]
        let nodes = system.nodes |> List.toArray

        let outputIds =
            [|
                for nodeId in 0 .. nodes.Length - 1 do
                    for t in tangentOrder do
                        yield (nodeId, t)
            |]

        let compute_positions (inputs: Dual[]) =
            let getInput id =
                match Map.tryFind id idIndex with
                | Some idx -> inputs[idx]
                | None -> failwith "position_provider: missing input id"

            let getValue (vid: VarId) =
                getInput (VarType vid)

            let getPosition (nodeId: NodeId) : RigidTransform =
                if nodeId = 0 then
                    identity
                else
                    let tangent =
                        [|
                            getInput (PositionType (nodeId, TX))
                            getInput (PositionType (nodeId, TY))
                            getInput (PositionType (nodeId, TZ))
                            getInput (PositionType (nodeId, RX))
                            getInput (PositionType (nodeId, RY))
                            getInput (PositionType (nodeId, RZ))
                        |]
                    fromTangent tangent

            let transforms = Array.zeroCreate<RigidTransform> nodes.Length
            for idx in 0 .. nodes.Length - 1 do
                match nodes[idx] with
                | Position _ -> transforms[idx] <- getPosition idx
                | Operation (op, prev) ->
                    transforms[idx] <- compose transforms[prev] (gradient_solver.eval_op getValue op)

            outputIds
            |> Array.collect (fun (nodeId, t) ->
                let tangent = log transforms[nodeId]
                let v =
                    match t with
                    | TX -> tangent[0]
                    | TY -> tangent[1]
                    | TZ -> tangent[2]
                    | RX -> tangent[3]
                    | RY -> tangent[4]
                    | RZ -> tangent[5]
                [| v |])

        let dualInputs = values |> Array.map constant
        let outputDuals = compute_positions dualInputs
        let jac =
            match jacobian compute_positions dualInputs with
            | Ok j -> j
            | Error msg -> failwith msg

        let outputValues =
            Array.zip outputIds (outputDuals |> Array.map (fun d -> d.value))

        outputValues, jac

    let jacobian_multiply (a: float[][]) (b: float[][]) : float[][] =
        if a.Length = 0 || b.Length = 0 then [||]
        else
            let aRows = a.Length
            let aCols = a[0].Length
            let bRows = b.Length
            let bCols = b[0].Length
            if aCols <> bRows then failwith "jacobian_multiply: dimension mismatch"
            Array.init aRows (fun i ->
                Array.init bCols (fun j ->
                    let mutable s = 0.0
                    for k in 0 .. aCols - 1 do
                        s <- s + a[i][k] * b[k][j]
                    s))

    let bind (fn: SolverValues<'A> -> SolverOutput<'B>) : (SolverOutput<'A> -> SolverOutput<'B>) =
        fun (x, j_in) ->
            let y, j_f = fn x
            let j_out = jacobian_multiply j_f j_in
            y, j_out
    
    let (>>=) (f: SolverValues<'A> -> SolverOutput<'B>) (g: SolverValues<'B> -> SolverOutput<'C>) =
        fun x ->
            let y, j = f x
            bind g (y, j)

    // -------------------------------------------------------------------------
    // Virtual work: force projection
    // -------------------------------------------------------------------------

    let private normalize3 (x, y, z) =
        let n = sqrt (x * x + y * y + z * z)
        if n < 1e-10 then (1.0, 0.0, 0.0)
        else (x / n, y / n, z / n)

    /// Get local axis for operation (before rotation to world frame)
    let private get_local_axis (op: OperationType) : float[] * bool =
        // Returns (axis, isTranslation)
        match op with
        | OneDofTransOp (ax, ay, az, _) ->
            let nx, ny, nz = normalize3 (ax, ay, az)
            [| nx; ny; nz |], true
        | OneDofRotOp (ax, ay, az, _) ->
            let nx, ny, nz = normalize3 (ax, ay, az)
            [| nx; ny; nz |], false
        | TwoDofTransOp _ -> [| 1.0; 0.0; 0.0 |], true  // placeholder
        | TwoDofRotOp _ -> [| 1.0; 0.0; 0.0 |], false
        | ThreeDofTransOp _ -> [| 1.0; 0.0; 0.0 |], true
        | ThreeDofRotOp _ -> [| 1.0; 0.0; 0.0 |], false

    /// Rotate a vector by a quaternion (from rotation angles rx, ry, rz)
    let private rotate_by_angles (rx: float) (ry: float) (rz: float) (v: float[]) : float[] =
        let q = DualQuaternion.exp [| DualNumber.constant rx; DualNumber.constant ry; DualNumber.constant rz |]
        let vDual = [| DualNumber.constant v[0]; DualNumber.constant v[1]; DualNumber.constant v[2] |]
        let rotated = DualQuaternion.rotate q vDual
        [| rotated[0].value; rotated[1].value; rotated[2].value |]

    /// Expand a DOF-space force to a 6D generalized force in WORLD coordinates.
    /// parentRotation is (rx, ry, rz) of the parent node in world frame.
    let expand_force_to_6d_world (op: OperationType) (parentRotation: float * float * float) (dofForce: float[]) : float[] =
        let rx, ry, rz = parentRotation
        match op with
        | OneDofTransOp (ax, ay, az, _) ->
            let nx, ny, nz = normalize3 (ax, ay, az)
            let worldAxis = rotate_by_angles rx ry rz [| nx; ny; nz |]
            let f = dofForce[0]
            [| worldAxis[0] * f; worldAxis[1] * f; worldAxis[2] * f; 0.0; 0.0; 0.0 |]
        | TwoDofTransOp _ ->
            // Axes are local X and Y, rotated to world
            let axisX = rotate_by_angles rx ry rz [| 1.0; 0.0; 0.0 |]
            let axisY = rotate_by_angles rx ry rz [| 0.0; 1.0; 0.0 |]
            [| axisX[0] * dofForce[0] + axisY[0] * dofForce[1]
               axisX[1] * dofForce[0] + axisY[1] * dofForce[1]
               axisX[2] * dofForce[0] + axisY[2] * dofForce[1]
               0.0; 0.0; 0.0 |]
        | ThreeDofTransOp _ ->
            // Full 3D force, rotated to world
            let worldForce = rotate_by_angles rx ry rz [| dofForce[0]; dofForce[1]; dofForce[2] |]
            [| worldForce[0]; worldForce[1]; worldForce[2]; 0.0; 0.0; 0.0 |]
        | OneDofRotOp (ax, ay, az, _) ->
            let nx, ny, nz = normalize3 (ax, ay, az)
            let worldAxis = rotate_by_angles rx ry rz [| nx; ny; nz |]
            let t = dofForce[0]
            [| 0.0; 0.0; 0.0; worldAxis[0] * t; worldAxis[1] * t; worldAxis[2] * t |]
        | TwoDofRotOp _ ->
            let axisX = rotate_by_angles rx ry rz [| 1.0; 0.0; 0.0 |]
            let axisY = rotate_by_angles rx ry rz [| 0.0; 1.0; 0.0 |]
            [| 0.0; 0.0; 0.0
               axisX[0] * dofForce[0] + axisY[0] * dofForce[1]
               axisX[1] * dofForce[0] + axisY[1] * dofForce[1]
               axisX[2] * dofForce[0] + axisY[2] * dofForce[1] |]
        | ThreeDofRotOp _ ->
            let worldTorque = rotate_by_angles rx ry rz [| dofForce[0]; dofForce[1]; dofForce[2] |]
            [| 0.0; 0.0; 0.0; worldTorque[0]; worldTorque[1]; worldTorque[2] |]

    let virtual_work_vector (system: System) (forces: (NodeId * float[])[]) (positions: SolverValues<NodeId * TangentType>) : SolverOutput<NodeId * TangentType> =
        let nodes = system.nodes |> List.toArray

        // Build map from NodeId to its rotation (rx, ry, rz) from positions
        let posMap =
            positions
            |> Array.fold (fun acc ((nid, t), v) ->
                let current = Map.tryFind nid acc |> Option.defaultValue (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
                let tx, ty, tz, rx, ry, rz = current
                let updated =
                    match t with
                    | TX -> (v, ty, tz, rx, ry, rz)
                    | TY -> (tx, v, tz, rx, ry, rz)
                    | TZ -> (tx, ty, v, rx, ry, rz)
                    | RX -> (tx, ty, tz, v, ry, rz)
                    | RY -> (tx, ty, tz, rx, v, rz)
                    | RZ -> (tx, ty, tz, rx, ry, v)
                Map.add nid updated acc) Map.empty

        let getRotation nid =
            match Map.tryFind nid posMap with
            | Some (_, _, _, rx, ry, rz) -> (rx, ry, rz)
            | None -> (0.0, 0.0, 0.0)

        // Expand each DOF force to 6D in world coordinates
        let force6dMap =
            forces
            |> Array.choose (fun (nid, dofForce) ->
                match nodes[nid] with
                | Operation (op, prevId) ->
                    // Force axis is in parent frame, so use parent's rotation
                    let parentRot = getRotation prevId
                    Some (nid, expand_force_to_6d_world op parentRot dofForce)
                | Position _ -> None)
            |> Map.ofArray

        let getForceComponent (nid: NodeId) (t: TangentType) : float =
            match Map.tryFind nid force6dMap with
            | Some f6 ->
                match t with
                | TX -> f6[0] | TY -> f6[1] | TZ -> f6[2]
                | RX -> f6[3] | RY -> f6[4] | RZ -> f6[5]
            | None -> 0.0

        let outputs =
            positions
            |> Array.map (fun ((nid, t), v) ->
                let f = getForceComponent nid t
                (nid, t), f * v)

        let n = outputs.Length
        let jac =
            Array.init n (fun i ->
                Array.init n (fun j ->
                    if i = j then
                        let ((nid, t), _) = outputs[i]
                        getForceComponent nid t
                    else 0.0))

        outputs, jac

    let summed_virtual_work (positions: SolverValues<NodeId * TangentType>) : SolverOutput<unit> =
        let total = positions |> Array.sumBy snd
        let jac = Array.init 1 (fun _ -> positions |> Array.map (fun _ -> 1.0))
        [| (), total |], jac

    // -------------------------------------------------------------------------
    // DOF direction provider (non-differentiable, just values)
    // -------------------------------------------------------------------------

    /// Get DOF directions in world coordinates for all operation nodes.
    /// Returns Map<NodeId, (float[] * bool)> where bool indicates isTranslation.
    let get_dof_directions (system: System) (positions: SolverValues<NodeId * TangentType>) : Map<NodeId, float[] * bool> =
        let nodes = system.nodes |> List.toArray

        // Build rotation map from positions
        let rotationMap =
            positions
            |> Array.fold (fun acc ((nid, t), v) ->
                let current = Map.tryFind nid acc |> Option.defaultValue (0.0, 0.0, 0.0)
                let rx, ry, rz = current
                let updated =
                    match t with
                    | RX -> (v, ry, rz)
                    | RY -> (rx, v, rz)
                    | RZ -> (rx, ry, v)
                    | _ -> current
                Map.add nid updated acc) Map.empty

        let getRotation nid =
            Map.tryFind nid rotationMap |> Option.defaultValue (0.0, 0.0, 0.0)

        // Rotate vector by quaternion from rotation angles
        let rotateToWorld (rx, ry, rz) (v: float[]) =
            let q = DualQuaternion.exp [| constant rx; constant ry; constant rz |]
            let vDual = [| constant v[0]; constant v[1]; constant v[2] |]
            let rotated = DualQuaternion.rotate q vDual
            [| rotated[0].value; rotated[1].value; rotated[2].value |]

        nodes
        |> Array.indexed
        |> Array.choose (fun (idx, node) ->
            match node with
            | Operation (op, prevId) ->
                let parentRot = getRotation prevId
                let localAxis, isTrans =
                    match op with
                    | OneDofTransOp (ax, ay, az, _) ->
                        let n = sqrt (ax*ax + ay*ay + az*az)
                        [| ax/n; ay/n; az/n |], true
                    | OneDofRotOp (ax, ay, az, _) ->
                        let n = sqrt (ax*ax + ay*ay + az*az)
                        [| ax/n; ay/n; az/n |], false
                    | TwoDofTransOp _ | ThreeDofTransOp _ -> [| 1.0; 0.0; 0.0 |], true
                    | TwoDofRotOp _ | ThreeDofRotOp _ -> [| 1.0; 0.0; 0.0 |], false
                let worldDir = rotateToWorld parentRot localAxis
                Some (idx, (worldDir, isTrans))
            | Position _ -> None)
        |> Map.ofArray

    /// Simple virtual work: W = Σ force * (dof_dir · position)
    /// DOF directions are constants (not differentiated).
    /// Only position contributes to the gradient.
    let virtual_work_loss
        (dofDirs: Map<NodeId, float[] * bool>)
        (forces: (NodeId * float)[])
        (positions: SolverValues<NodeId * TangentType>)
        : SolverOutput<unit> =

        // Build position map
        let posMap =
            positions
            |> Array.fold (fun acc ((nid, t), v) ->
                let current = Map.tryFind nid acc |> Option.defaultValue [| 0.0; 0.0; 0.0; 0.0; 0.0; 0.0 |]
                let idx = match t with TX -> 0 | TY -> 1 | TZ -> 2 | RX -> 3 | RY -> 4 | RZ -> 5
                current[idx] <- v
                Map.add nid current acc) Map.empty

        // Compute virtual work: W = Σ magnitude * (dir · pos)
        let mutable totalWork = 0.0
        for (nodeId, magnitude) in forces do
            match Map.tryFind nodeId dofDirs with
            | Some (dir, isTrans) ->
                let pos = Map.tryFind nodeId posMap |> Option.defaultValue [| 0.0; 0.0; 0.0; 0.0; 0.0; 0.0 |]
                let dotProd =
                    if isTrans then
                        dir[0] * pos[0] + dir[1] * pos[1] + dir[2] * pos[2]  // dir · translation
                    else
                        dir[0] * pos[3] + dir[1] * pos[4] + dir[2] * pos[5]  // axis · rotation
                totalWork <- totalWork + magnitude * dotProd
            | None -> ()

        // Jacobian: dW/d(position_i) = magnitude * dir_component (for matching nodes)
        let forceMap = forces |> Map.ofArray
        let jac =
            positions
            |> Array.map (fun ((nid, t), _) ->
                match Map.tryFind nid dofDirs, Map.tryFind nid forceMap with
                | Some (dir, isTrans), Some magnitude ->
                    let isMatchingComponent =
                        match t, isTrans with
                        | (TX | TY | TZ), true -> true
                        | (RX | RY | RZ), false -> true
                        | _ -> false
                    if isMatchingComponent then
                        let idx = match t with TX | RX -> 0 | TY | RY -> 1 | TZ | RZ -> 2
                        magnitude * dir[idx]
                    else 0.0
                | _ -> 0.0)

        [| (), totalWork |], [| jac |]


    // -------------------------------------------------------------------------
    // Simple tests
    // -------------------------------------------------------------------------

    let private assert_close (label: string) (expected: float) (actual: float) (eps: float) =
        if System.Math.Abs(actual - expected) > eps then
            failwith (sprintf "%s expected %.6f got %.6f" label expected actual)

    /// Simple sanity test for dx/dc on a 1-DOF translation chain:
    /// var0 should track constant var1, so d(var0)/d(var1) ~= 1.
    let test_dxdc_simple () =
        let system =
            { nodes =
                [ Position (0, [])
                  Operation (OneDofTransOp (1.0, 0.0, 0.0, 0), 0)   // var0
                  Operation (OneDofTransOp (1.0, 0.0, 0.0, 1), 0)   // var1 (constant)
                  Position (3, [1; 2]) ]
              nodeNames = Map.empty
              varNames = Map.empty }

        let constants : SolverValues<VarId> = [| (1, 0.5) |]
        let values, jac = gradient_solver.solve_system_with_jacobian system constants

        // Expect dx/dc to be (nx x nc)
        if jac.Length = 0 || jac[0].Length <> 1 then
            failwith "dxdc has unexpected shape"

        // First row corresponds to var0 (only non-constant var)
        let dvar0_dconst = jac[0][0]
        assert_close "dvar0/dconst" 1.0 dvar0_dconst 1e-2
        printfn "test_dxdc_simple: values=%A" values
        printfn "test_dxdc_simple: ok (dvar0/dconst=%.4f)" dvar0_dconst

    /// Slightly more complex chain with two branches collapsed into a position.
    let test_dxdc_branching () =
        let system =
            { nodes =
                [ Position (0, [])
                  // Branch A: tx var0
                  Operation (OneDofTransOp (1.0, 0.0, 0.0, 0), 0)
                  // Branch B: ty const var1 -> rz var2 -> tx const var3 -> rz var4
                  Operation (OneDofTransOp (0.0, 1.0, 0.0, 1), 0)
                  Operation (OneDofRotOp (0.0, 0.0, 1.0, 2), 2)
                  Operation (OneDofTransOp (1.0, 0.0, 0.0, 3), 3)
                  Operation (OneDofRotOp (0.0, 0.0, 1.0, 4), 4)
                  // Collapse
                  Position (6, [1; 5]) ]
              nodeNames = Map.empty
              varNames = Map.empty }

        let mutable constants : SolverValues<VarId> = [| 0, 1.0; 1, 1.0 |]

        let forces : (NodeId * float)[] = [| 4, -1.0 |]

        let eval_work (consts: SolverValues<VarId>) =
            let solverOutput = value_solver system consts
            let positionsOutput = (bind (position_provider system)) solverOutput
            let positions, posJac = positionsOutput

            let dofDirs = get_dof_directions system positions
            let workOutput, workJac = virtual_work_loss dofDirs forces positions
            let fullJac = jacobian_multiply workJac posJac
            let work = workOutput |> Array.sumBy snd
            work, fullJac, positions

        let maxSteps = 6
        for step in 0 .. maxSteps - 1 do
            let work, fullJac, _positions = eval_work constants
            printfn "newton: step=%d work=%.6f constants=%A" step work constants
            if System.Math.Abs(work) < 1e-6 then
                printfn "newton: converged"
            else
                let jrow = fullJac[0]
                let denom = jrow |> Array.sumBy (fun v -> v * v)
                if denom > 1e-12 then
                    let delta = jrow |> Array.map (fun v -> -v * work / denom)
                    constants <- constants |> Array.mapi (fun i (vid, v) -> vid, v + delta.[i])

        let work, fullJac, positions = eval_work constants
        let colLabels = constants |> Array.map (fun (vid, _) -> sprintf "Var%d" vid)
        let rowLabels = [| "Work" |]
        printfn "%s" (DualNumber.string_jacobian fullJac colLabels rowLabels)
        printfn "\nVirtual work = %.6f" work

        // Debug: show DOF direction for node 4
        let dofDirs = get_dof_directions system positions
        match Map.tryFind 4 dofDirs with
        | Some (dir, isTrans) ->
            printfn "Node 4 DOF direction (world): [%.4f, %.4f, %.4f] (%s)"
                dir[0] dir[1] dir[2] (if isTrans then "translation" else "rotation")
        | None -> ()

    test_dxdc_branching ()
