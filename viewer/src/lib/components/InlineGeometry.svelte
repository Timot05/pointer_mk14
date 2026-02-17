<script>
    import { T } from '@threlte/core'
    import { BufferGeometry, Float32BufferAttribute, MeshStandardMaterial } from 'three'
    import { cadToThreePos, cadToThreeQuat, toScalarLast } from '../utils/coordinateUtils.js'

    export let vertices = []   // Array of [x,y,z] float arrays
    export let triangles = []  // Array of [i,j,k] index arrays
    export let transform = { pos: [0,0,0], quat: [1,0,0,0] }

    // Build Three.js BufferGeometry from flat vertex/index data
    function buildGeometry(verts, tris) {
        const geo = new BufferGeometry()

        // Flatten vertices: [[x,y,z], ...] → Float32Array
        const posArr = new Float32Array(verts.length * 3)
        for (let i = 0; i < verts.length; i++) {
            posArr[i * 3]     = verts[i][0]
            posArr[i * 3 + 1] = verts[i][1]
            posArr[i * 3 + 2] = verts[i][2]
        }
        geo.setAttribute('position', new Float32BufferAttribute(posArr, 3))

        // Flatten triangles: [[a,b,c], ...] → Uint32Array
        const idxArr = new Uint32Array(tris.length * 3)
        for (let i = 0; i < tris.length; i++) {
            idxArr[i * 3]     = tris[i][0]
            idxArr[i * 3 + 1] = tris[i][1]
            idxArr[i * 3 + 2] = tris[i][2]
        }
        geo.setIndex(Array.from(idxArr))

        geo.computeVertexNormals()
        return geo
    }

    $: geometry = buildGeometry(vertices, triangles)
    $: pos = cadToThreePos(transform.pos)
    $: quat = cadToThreeQuat(toScalarLast(transform.quat))
</script>

{#if geometry}
    <T.Mesh position={pos} quaternion={quat}>
        <T is={geometry} />
        <T.MeshStandardMaterial color="#8899aa" metalness={0.1} roughness={0.6} />
    </T.Mesh>
{/if}
