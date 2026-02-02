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
    let build_chain (system: System) (nodeId: NodeId) : NodeId * NodeId list =
        let nodes = system.nodes |> List.toArray
        let rec walk nid acc =
            match nodes[nid] with
            | Position _ -> nid, List.rev acc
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

    /// Solve a system end-to-end: build residual, defaults, run solver.
    let solve_system (system: System) (constants: SolverValues<VarId>) =
        let residualFn = make_residual_fn system constants
        let initValues = build_initial_values system constants
        solve residualFn initValues defaultConfig

module testing_pipeline =

    open DualNumber
    open DualRigidTransform
    open model

    // Now to the actual problem at hand

    // This will be an iterative solver to find the values of unknow variables (suing a residual)
    let value_solver (system: System) (constants: SolverValues<VarId>) (initial_values: SolverValues<VarId>) : SolverOutput<VarId> =
        failwith "not implemented"
    
    let some_system = { nodes = []; nodeNames = Map.empty; varNames = Map.empty }
    let some_constants = [||]
    let curried_value_solver = value_solver some_system some_constants
    
    // This will provide us with the positions given the values of all the variables
    let position_provider (input: SolverValues<VarId>) : SolverOutput<NodeId * TangentType * float> =
        failwith "not implemented"

    let jacobian_multiply (a: float[][]) (b: float[][]) : float[][] =
        failwith "not implemented"

    let bind (fn: SolverValues<'A> -> SolverOutput<'B>) : (SolverOutput<'A> -> SolverOutput<'B>) =
        fun (x, j_in) ->
            let y, j_f = fn x
            let j_out = jacobian_multiply j_in j_f
            y, j_out
    
    let bound = bind position_provider
    let total = curried_value_solver >> bound

    // -------------------------------------------------------------------------
    // Virtual work: force projection
    // -------------------------------------------------------------------------

    let forces : (NodeId * float[])[] = [||]

    let tangentIndex = function
        | TX -> 0 | TY -> 1 | TZ -> 2
        | RX -> 3 | RY -> 4 | RZ -> 5

    /// Compute virtual work W = Σ F_i · p_i and its gradient dW/dp
    /// using dual numbers for automatic differentiation.
    let compute_virtual_work
        (forces: (NodeId * float[])[])
        (positions: SolverValues<NodeId * TangentType * float>)
        : SolverOutput<unit> =
        let forceMap = forces |> Map.ofArray

        let work_fn (dualPositions: Dual[]) =
            positions
            |> Array.mapi (fun i ((nid, tangent, _), _) ->
                forceMap
                |> Map.tryFind nid
                |> Option.map (fun fv -> mul (constant fv[tangentIndex tangent]) dualPositions[i])
                |> Option.defaultValue (constant 0.0))
            |> Array.reduce add
            |> Array.singleton

        let dualInputs = positions |> Array.map (fun (_, v) -> constant v)
        let gradient = match jacobian work_fn dualInputs with Ok j -> j | Error e -> failwith e
        let workResult = work_fn dualInputs
        let work = workResult[0].value

        [| (), work |], gradient

    let with_forces forces = compute_virtual_work forces |> bind
    let equilibrium = total >> with_forces forces






    // // -------------------------
    // // float vec helpers
    // // -------------------------
    // let inline f3 (x,y,z) = (x,y,z)

    // let inline dot3f (ax,ay,az) (bx,by,bz) = ax*bx + ay*by + az*bz


    // let inline cross3f (ax,ay,az) (bx,by,bz) =
    //     ( ay*bz - az*by,
    //     az*bx - ax*bz,
    //     ax*by - ay*bx )

    // let inline norm3f (x,y,z) = sqrt (x*x + y*y + z*z)

    // let normalize3f (x,y,z) =
    //     let n = norm3f (x,y,z)
    //     if n = 0.0 then invalidArg "axis" "zero-length axis"
    //     (x/n, y/n, z/n)

    // /// Build an orthonormal basis (u,v,w) where w is the normalized axis.
    // /// u and v span the plane perpendicular to w.
    // let basisFromAxis (axis: float*float*float) =
    //     let w = normalize3f axis
    //     // pick a helper not parallel to w
    //     let hx,hy,hz =
    //         let wx,wy,wz = w
    //         if abs wx < 0.9 then (1.0,0.0,0.0) else (0.0,1.0,0.0)
    //     let u = cross3f w (hx,hy,hz) |> normalize3f
    //     let v = cross3f w u
    //     u, v, w

    // // -------------------------
    // // Dual dot with constant float basis
    // // -------------------------
    // let dot3DualConst (bx,by,bz) (v: DualNumber.Dual[]) =
    //     // v length 3
    //     DualNumber.add
    //         (DualNumber.add (DualNumber.mul (DualNumber.constant bx) v[0])
    //                         (DualNumber.mul (DualNumber.constant by) v[1]))
    //         (DualNumber.mul (DualNumber.constant bz) v[2])
    // let rotateVecByQuat (q: DualQuaternion.Quaternion) (v: DualNumber.Dual[]) =
    //     DualQuaternion.rotate q v

    // /// full 6D error [dt; dr] but expressed in `frame` coordinates
    // let error6_in_frame (frame: DualRigidTransform.RigidTransform)
    //                     (a: DualRigidTransform.RigidTransform)
    //                     (b: DualRigidTransform.RigidTransform) : DualNumber.Dual[] =
    //     let e6 = DualRigidTransform.error_between a b // [dx dy dz rx ry rz] (world-ish)

    //     let invFrameRot = DualQuaternion.conjugate frame.rotation

    //     let dtW = [| e6[0]; e6[1]; e6[2] |]
    //     let drW = [| e6[3]; e6[4]; e6[5] |]

    //     let dtL = rotateVecByQuat invFrameRot dtW
    //     let drL = rotateVecByQuat invFrameRot drW

    //     [| dtL[0]; dtL[1]; dtL[2]; drL[0]; drL[1]; drL[2] |]

    // let error_between_constrained
    //     (frame: DualRigidTransform.RigidTransform)
    //     (ct: ConstraintType)
    //     (cs: ConstraintStatus)
    //     (a: DualRigidTransform.RigidTransform)
    //     (b: DualRigidTransform.RigidTransform) : DualNumber.Dual[] =

    //     let e6 = error6_in_frame frame a b
    //     let dt = [| e6[0]; e6[1]; e6[2] |]
    //     let dr = [| e6[3]; e6[4]; e6[5] |]

    //     // If locked, constrain all DOFs (use FixedConstraint)
    //     let effective_ct = if cs = Fixed then FixedPosition else ct

    //     match effective_ct with
    //     | FixedPosition ->
    //         Array.concat [dt; dr]
    //     | ThreeDofRotConstraint ->
    //         // rotation free => constrain translation only
    //         dt

    //     | TwoDofRotConstraint ->
    //         // free Rx,Ry (in joint frame) => constrain translation + Rz
    //         [| dt[0]; dt[1]; dt[2]; dr[2] |]

    //     | OneDofRotConstraint (ax,ay,az) ->
    //         // free rotation about axis => constrain the two components perpendicular to axis
    //         let u,v,_w = basisFromAxis (ax,ay,az)
    //         let rU = dot3DualConst u dr
    //         let rV = dot3DualConst v dr
    //         [| dt[0]; dt[1]; dt[2]; rU; rV |]

    //     // -------------------------
    //     // Translation constraints
    //     // -------------------------
    //     | ThreeDofTransConstraint ->
    //         // translation free => constrain rotation only
    //         dr

    //     | TwoDofTransConstraint ->
    //         // free Tx,Ty (in joint frame) => constrain Tz + rotation
    //         [| dt[2]; dr[0]; dr[1]; dr[2] |]

    //     | OneDofTransConstraint (ax,ay,az) ->
    //         // free translation along axis => constrain the two components perpendicular to axis
    //         let u,v,_w = basisFromAxis (ax,ay,az)
    //         let tU = dot3DualConst u dt
    //         let tV = dot3DualConst v dt
    //         [| tU; tV; dr[0]; dr[1]; dr[2] |]


    // let op_to_rigid_transform (op: OperationType) : RigidTransform =
    //     let get_value (value: ValueType) : float =
    //         match value with
    //         | Free f -> f
    //         | Set s -> s
    //     match op with
    //     | OneDofRotOp (x, y, z, value) -> fromRotation (fromAxisAngle (x, y, z) (constant (get_value value)))
    //     | TwoDofRotOp (value1, value2) -> fromRotation (DualQuaternion.exp [| constant (get_value value1); constant (get_value value2); constant 0.0 |])
    //     | ThreeDofRotOp (value1, value2, value3) -> fromRotation (DualQuaternion.exp [| constant (get_value value1); constant (get_value value2); constant (get_value value3) |])
    //     | OneDofTransOp (x, y, z, value) -> fromTranslation (fromAxisDisplacement (x, y, z) (get_value value))
    //     | TwoDofTransOp (value1, value2) -> fromTranslation (DualTranslation.newTranslation (constant (get_value value1)) (constant (get_value value2)) (constant 0.0))
    //     | ThreeDofTransOp (value1, value2, value3) -> fromTranslation (DualTranslation.newTranslation (constant (get_value value1)) (constant (get_value value2)) (constant (get_value value3)))
    //     | _ -> failwith (sprintf "can't convert operation to rigid transform")

    // let is_op_free (op: OperationType) : bool =
    //     match op with 
    //     | OneDofRotOp (_, _, _, Free _) -> true
    //     | TwoDofRotOp (Free _, Free _) -> true
    //     | ThreeDofRotOp (Free _, Free _, Free _) -> true
    //     | OneDofTransOp (_, _, _, Free _) -> true
    //     | TwoDofTransOp (Free _, Free _) -> true
    //     | ThreeDofTransOp (Free _, Free _, Free _) -> true
    //     | OneDofRotOp (_, _, _, Set _) -> false
    //     | TwoDofRotOp (Set _, Set _) -> false
    //     | ThreeDofRotOp (Set _, Set _, Set _) -> false
    //     | OneDofTransOp (_, _, _, Set _) -> false
    //     | TwoDofTransOp (Set _, Set _) -> false
    //     | ThreeDofTransOp (Set _, Set _, Set _) -> false
    //     | _ -> failwith (sprintf "can't have a set value for a free operation")

    // // Create the list of all input nodes and the list of constraints
    // let prepare_residual (system: System) : (NodeId[] * (NodeId * NodeId * ConstraintType)[]) =
    //     let free_node_ids : NodeId[] =
    //         system.nodes 
    //         |> Array.indexed
    //         |> Array.filter (fun (_, (n, _)) -> match n with | Position _ -> false | Operation (op_type, _) -> is_op_free op_type) 
    //         |> Array.map (fun (nodeId, (n, _)) -> match n with | Operation (_, _) -> Some nodeId | _ -> failwith (sprintf "can only deal with operations at this point"))
    //         |> Array.choose id
        
    //     let position_node_ids : NodeId[] =
    //         system.nodes 
    //         |> Array.indexed
    //         |> Array.filter (fun (nodeId, (n, _)) -> match n with | Position _ when nodeId <> 0 -> true | _ -> false) 
    //         |> Array.map (fun (nodeId, (n, _)) -> match n with | Position _ -> Some nodeId | _ -> None)
    //         |> Array.choose id
        
    //     let input_node_ids = Array.append free_node_ids position_node_ids

    //     // now, for each node, we want to find the ancestors.

    //     let find_ancestors (node_id: NodeId) : NodeId[] =
    //         match system.nodes[node_id] with
    //         | Position (_, prev_ids), _ -> prev_ids |> List.toArray
    //         | Operation (_, _), _ -> [| node_id |]
        
    //     // now, for each node, we should add the constraints it's being subjected to

    //     let get_constraint_type (node_id: NodeId) : ConstraintType =
    //         match system.nodes[node_id] with
    //         | Position (_, _), _ -> FixedPosition
    //         | Operation (op_type, _), _ ->
    //             match op_type with
    //             | OneDofRotOp (x, y, z, _) -> OneDofRotConstraint (x, y, z)
    //             | TwoDofRotOp (_, _) -> TwoDofRotConstraint
    //             | ThreeDofRotOp (_, _, _) -> ThreeDofRotConstraint
    //             | OneDofTransOp (x, y, z, _) -> OneDofTransConstraint (x, y, z)
    //             | TwoDofTransOp (_, _) -> TwoDofTransConstraint
    //             | ThreeDofTransOp (_, _, _) -> ThreeDofTransConstraint
    //             | _ -> failwith (sprintf "can't have a constraint type for a free operation")

    //     let constraints : (NodeId * NodeId * ConstraintType)[] =
    //         input_node_ids
    //         |> Array.collect (fun node_id ->
    //             find_ancestors node_id
    //             |> Array.map (fun ancestor_id -> (node_id, ancestor_id, get_constraint_type node_id))
    //         )
        
    //     input_node_ids, constraints
    
    // // // Create the names of the residual input variables and the constraint outputs
    // // let name_vectors (system: System) (vectors: (NodeId[] * (NodeId * NodeId)[])) : (string[] * string[]) =
    // //     let get_name (node_id: NodeId) : string =
    // //         match system.nodes[node_id] with
    // //         | _, Some name -> name
    // //         | _, None -> sprintf "node%d" node_id
        
    // //     let input_vec, output_vec = vectors
    // //     let input_names = input_vec |> Array.map get_name
    // //     let output_names = output_vec |> Array.map (fun (first, second) -> get_name first + " - " + get_name second)
    // //     input_names, output_names

    // let constraint_component_labels (ct: ConstraintType) : string[] =
    //     match ct with
    //     | FixedConstraint -> [| "x"; "y"; "z"; "rx"; "ry"; "rz" |]
    //     | ThreeDofRotConstraint -> [| "x"; "y"; "z" |]
    //     | TwoDofRotConstraint   -> [| "x"; "y"; "z"; "rz" |]
    //     | OneDofRotConstraint _ -> [| "x"; "y"; "z"; "r_perp1"; "r_perp2" |]
    //     | ThreeDofTransConstraint -> [| "rx"; "ry"; "rz" |]
    //     | TwoDofTransConstraint   -> [| "z"; "rx"; "ry"; "rz" |]
    //     | OneDofTransConstraint _ -> [| "t_perp1"; "t_perp2"; "rx"; "ry"; "rz" |]

    // let name_vectors (system: System) (vectors: (NodeId[] * (NodeId * NodeId * ConstraintType)[])) : (string[] * string[]) =
    //     let get_name (node_id: NodeId) : string =
    //         match system.nodes[node_id] with
    //         | _, Some name -> name
    //         | _, None -> sprintf "node%d" node_id

    //     let input_vec, output_vec = vectors
    //     let input_names = input_vec |> Array.map get_name

    //     let output_names =
    //         output_vec
    //         |> Array.collect (fun (first, second, ct) ->
    //             let baseName = get_name first + " - " + get_name second
    //             constraint_component_labels ct
    //             |> Array.map (fun comp -> sprintf "%s_%s" baseName comp)
    //         )

    //     input_names, output_names

    // let get_tangent (input_vector_ids: NodeId[]) (input_vector_values: Dual[]) (id: NodeId) : RigidTransform =
    //     // Node 0 (origin) is fixed and has no disturbance
    //     if id = 0 then
    //         DualRigidTransform.identity
    //     else
    //         match Array.tryFindIndex (fun x -> x = id) input_vector_ids with
    //         | Some index ->
    //             let position = index * 6
    //             let tangent = input_vector_values[position .. position + 5]
    //             fromTangent tangent
    //         | None ->
    //             failwith (sprintf "Node %d not found in input_vector_ids" id)
    
    // let rec get_pos_exact (system: System) (node_id: NodeId) : RigidTransform =
    //     match system.nodes[node_id] with
    //     | Position (pos, _), _ -> pos
    //     | Operation (op_type, prev_node_id), _
    //     | Operation (op_type, prev_node_id), _ -> compose (get_pos_exact system prev_node_id) (op_to_rigid_transform op_type)
    
    // let rec get_pos_disturbed (system: System) (disturbed_tfms: NodeId -> RigidTransform) (node_id: NodeId) : RigidTransform =
    //     match system.nodes[node_id] with
    //     | Position (pos, _), _ -> compose pos (disturbed_tfms node_id)
    //     | Operation (op_type, prev_node_id), _ when is_op_free op_type -> // free operation
    //         compose (get_pos_exact system prev_node_id) (op_to_rigid_transform op_type)
    //         |> fun last_tfm -> compose last_tfm (disturbed_tfms node_id)
    //     | Operation (op_type, prev_node_id), _ -> compose (get_pos_disturbed system disturbed_tfms prev_node_id) (op_to_rigid_transform op_type)
    
    // let get_pos_disturbed_tail (system: System) (disturbed_tfms: NodeId -> RigidTransform) (node_id: NodeId) : RigidTransform =
    //     match system.nodes[node_id] with
    //     | Position (pos, _), _ -> compose pos (disturbed_tfms node_id)  // For Position nodes, tail is just the disturbed position
    //     | Operation (op_type, prev_node_id), _ -> compose (get_pos_disturbed system disturbed_tfms prev_node_id) (op_to_rigid_transform op_type)
    
    // let build_disturbance_vector (input_vector_ids: NodeId[]) (disturbances: NodeId -> RigidTransform) : Dual[] =
    //     input_vector_ids
    //     |> Array.collect (fun id -> disturbances id|> DualRigidTransform.log)
    
    // let get_zero_vector (input_vector_ids: NodeId[]) : Dual[] =
    //     Array.init (6 * input_vector_ids.Length) (fun _ -> constant 0.0)

    // // let build_residual (system: System) (disturbed_tfms: Dual[] -> NodeId -> RigidTransform) (constraints: (NodeId * NodeId)[]) : Dual[] -> Dual[] =
    // //     fun (q: Dual[]) ->
    // //         // prepare the functions
    // //         let disturbances = disturbed_tfms q
    // //         let get_tail = get_pos_disturbed_tail system disturbances
    // //         let get_disturbed = get_pos_disturbed system disturbances

    // //         // build the residual
    // //         constraints
    // //         |> Array.collect (fun (first, second) ->
    // //             let error = error_between (get_tail first) (get_disturbed second)
    // //             error)
    // let build_residual
    //     (system: System)
    //     (disturbed_tfms: Dual[] -> NodeId -> RigidTransform)
    //     (constraints: (NodeId * NodeId * ConstraintType)[])
    //     (node_statuses: NodeId -> ConstraintStatus)
    //     : Dual[] -> Dual[] =

    //     fun (q: Dual[]) ->
    //         let disturbances = disturbed_tfms q
    //         let get_tail = get_pos_disturbed_tail system disturbances
    //         let get_disturbed = get_pos_disturbed system disturbances

    //         constraints
    //         |> Array.collect (fun (first, second, ctype) ->
    //             // Pick a frame where the constraint axes live.
    //             // Usually: the ancestor/joint frame. Here: use the ancestor pose.
    //             let frame = get_disturbed second
    //             error_between_constrained frame ctype (node_statuses first) (get_tail first) (get_disturbed second)
    //         )

    // // -------------------------------------------------------------------------
    // // Lagrange multiplier solver
    // // -------------------------------------------------------------------------
    
    // let solve_lagrange_multipliers (jacobian: float[][]) (generalized_forces: float[]) : Result<float[], string> =
    //     if jacobian.Length = 0 then
    //         Ok [||]
    //     else
    //         let rows = jacobian.Length
    //         let cols = jacobian[0].Length
            
    //         if generalized_forces.Length <> cols then
    //             Error (sprintf "expected %d generalized forces, got %d" cols generalized_forces.Length)
    //         else
    //             // Check if all rows have the same length
    //             let inconsistent = jacobian |> Array.exists (fun row -> row.Length <> cols)
    //             if inconsistent then
    //                 Error "jacobian rows have inconsistent lengths"
    //             else
    //                 try
    //                     // Build matrix from jacobian
    //                     let jMat = Matrix<double>.Build.DenseOfRowArrays(jacobian)
    //                     let jt = jMat.Transpose()
                        
    //                     // Compute lhs = J * J^T
    //                     let lhs = jMat * jt
                        
    //                     // Compute rhs = -J * q
    //                     let qVec = Vector<double>.Build.DenseOfArray(generalized_forces)
    //                     let rhs = -(jMat * qVec)
                        
    //                     // Solve linear system: lhs * lambda = rhs
    //                     let lambda = lhs.Solve(rhs)
                        
    //                     let residual = lhs * lambda - rhs
    //                     let residualNorm = residual.L2Norm()
    //                     if residualNorm < 1e-9 then Ok (lambda.ToArray()) else Error (sprintf "invalid solution, residual = %g" residualNorm)
    //                 with
    //                 | ex -> Error (sprintf "failed to solve for reaction loads: %s" ex.Message)

    // // -------------------------------------------------------------------------
    // // Test: build_residual
    // // -------------------------------------------------------------------------

    // let test_disturbances_functions () =
    //     // Build the system
    //     let origin = Position (DualRigidTransform.identity, []), Some "origin"
    //     let op1 = Operation (OneDofTransOp (1.0, 0.0, 0.0, Free 1.0), 0), Some "op1"
    //     let opfixed = Operation (OneDofTransOp (0.0, 1.0, 0.0, Set 1.0), 1), Some "opfixed"
    //     let op2 = Operation (OneDofTransOp (0.0, 0.0, 1.0, Free 1.0), 2), Some "op2"
    //     let cap = Position (fromTranslation (DualTranslation.newTranslation (constant 1.0) (constant 1.0) (constant 1.0)), [3]), Some "cap"
    //     let system = { nodes = [| origin; op1; opfixed; op2; cap |] }

    //     // Test the disturbance functions
    //     let disturbed_tfms_fn = 
    //         fun (node_id: NodeId) ->
    //             match node_id with
    //             | 4 -> fromTranslation (DualTranslation.newTranslation (constant 0.0) (constant 0.0) (constant -1.0))
    //             | 3 -> fromTranslation (DualTranslation.newTranslation (constant 0.0) (constant -1.0) (constant 0.0))
    //             | 1 -> fromTranslation (DualTranslation.newTranslation (constant 0.0) (constant 1.0) (constant 0.0))
    //             | 0 -> fromTranslation (DualTranslation.newTranslation (constant 0.0) (constant 0.0) (constant 1.0))
    //             | _ -> failwith (sprintf "Unexpected node, got: %d" node_id)
        
        
    //     let actual_tfm = get_pos_exact system 3
    //     let disturbed_tfm = get_pos_disturbed system disturbed_tfms_fn 3
    //     let disturbed_tfm_tail = get_pos_disturbed_tail system disturbed_tfms_fn 3

    //     printfn "actual_tfm: %A" (DualTranslation.print_translation actual_tfm.translation)
    //     printfn "disturbed_tfm: %A" (DualTranslation.print_translation disturbed_tfm.translation)
    //     printfn "disturbed_tfm_tail: %A" (DualTranslation.print_translation disturbed_tfm_tail.translation)

    //     let cap_tfm = get_pos_exact system 4
    //     let cap_disturbed_tfm = get_pos_disturbed system disturbed_tfms_fn 4

    //     printfn "cap_tfm: %A" (DualTranslation.print_translation cap_tfm.translation)
    //     printfn "cap_disturbed_tfm: %A" (DualTranslation.print_translation cap_disturbed_tfm.translation)

    //     // Build the input vector

    //     let input_vector_ids, constraints = prepare_residual system
    //     let input_names, output_names = name_vectors system (input_vector_ids, constraints)

    //     let input_vector = build_disturbance_vector input_vector_ids disturbed_tfms_fn

    //     // Build the residual
    //     let fn = get_tangent input_vector_ids
    //     let node_status: NodeId -> ConstraintStatus = fun node_id -> match node_id with | 1 -> Fixed | 3 -> Fixed | _ -> Passive
    //     let residual_fn = build_residual system fn constraints node_status
    //     let res = residual_fn input_vector

    //     // Print the residual
    //     output_names
    //     |> Array.iteri (fun i name ->
    //         printf "constraint for %s" name
    //         let position = i * 6
    //         res[position .. position + 5]
    //         |> Array.iteri (fun j v ->
    //             printf " %8.4f" v.value
    //         )
    //         printfn ""
    //         )
            
    //     // Build the jacobian
    //     printfn "Testing jacobian..."
    //     let zero_vector = get_zero_vector input_vector_ids
    //     let res = residual_fn zero_vector
    //     let jacobian = match jacobian residual_fn zero_vector with | Ok jacobian -> jacobian | Error msg -> failwith (sprintf "Failed to compute jacobian: %s" msg)

    //     output_names
    //     |> Array.iteri (fun i name ->
    //         printf "constraint for %s" name
    //         let position = i * 6
    //         res[position .. position + 5]
    //         |> Array.iteri (fun j v ->
    //             printf " %8.4f" v.value
    //         )
    //         printfn ""
    //         )   
        
    //     // Generate column labels (input DOFs)
    //     let dof_names = [| "x"; "y"; "z"; "rx"; "ry"; "rz" |]
    //     let column_labels = 
    //         input_names
    //         |> Array.collect (fun name -> dof_names |> Array.map (fun dof -> sprintf "%s_%s" name dof))
        
    //     // Generate row labels (constraint DOFs)
    //     let row_labels = output_names
    //         // |> Array.collect (fun name -> dof_names |> Array.map (fun dof -> sprintf "%s_%s" name dof))
        
    //     printfn "%s" (string_jacobian jacobian column_labels row_labels)

    //     // Finally, test the lagrange solver
    //     let disturbed_tfms_fn = 
    //         fun (node_id: NodeId) ->
    //             match node_id with
    //             | 4 -> fromTranslation (DualTranslation.newTranslation (constant 0.0) (constant 0.0) (constant 1.0))
    //             | _ -> DualRigidTransform.identity
        
    //     let generalized_forces = build_disturbance_vector input_vector_ids disturbed_tfms_fn |> Array.map (fun d -> d.value)
    //     let solution = match solve_lagrange_multipliers jacobian generalized_forces with | Ok solution -> solution | Error msg -> failwith (sprintf "Failed to solve for Lagrange multipliers: %s" msg)
    //     output_names
    //     |> Array.iteri (fun i name ->
    //         printf "constraint for %s" name
    //         let position = i * 6
    //         solution[position .. position + 5]
    //         |> Array.iteri (fun j v ->
    //             printf " %8.4f" v
    //         )
    //         printfn ""
    //         )

    // test_disturbances_functions () |> ignore


