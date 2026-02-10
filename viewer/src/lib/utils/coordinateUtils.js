// Coordinate conversion utilities for CAD to Three.js and vice versa
import { Quaternion } from 'three';
import { Vector3 } from 'three';

// JS reaching new level of terribleness.
// Make sure to clone the quaternion before multiplying, otherwise it mutates the constant, obviously.
const rotationQuat = new Quaternion(-0.707107, 0, 0, 0.707107);

/**
 * Convert CAD coordinates to Three.js coordinates
 * @param {number[]} p - CAD position [x, y, z]
 * @returns {number[]} Three.js position [x, y, z]
 */
export function cadToThreePos(p) {
    return [p[0], p[2], -p[1]]; // CAD Y is Three.js Z, CAD Z is Three.js -Y, CAD X is Three.js X
}

/**
 * Convert CAD quaternion to Three.js quaternion
 * @param {number[]} q - CAD quaternion [w, x, y, z]
 * @returns {number[]} Three.js quaternion [x, y, z, w]
 */
export function toScalarLast(q) {
    return [q[1], q[2], q[3], q[0]];
}

export function toScalarFirst(q) {
    return [q[3], q[0], q[1], q[2]];
}

export function cadToThreeQuat(q) {
    return [q[0], q[2], -q[1], q[3]];
}

/**
 * Convert Three.js coordinates to CAD coordinates
 * @param {number[]} p - Three.js position [x, y, z]
 * @returns {number[]} CAD position [x, y, z]
 */
export function threeToCadPos(p) {
    return [p[2], p[0], p[1]];
}

/**
 * Convert Three.js quaternion to CAD quaternion
 * @param {number[]} q - Three.js quaternion [x, y, z, w]
 * @returns {number[]} CAD quaternion [w, x, y, z]
 */
export function threeToCadQuat(q) {
    return [q[3], q[2], q[0], q[1]];
}

/**
 * Convert CAD position and quaternion to Three.js format
 * @param {number[]} pos - CAD position [x, y, z]
 * @param {number[]} quat - CAD quaternion [w, x, y, z]
 * @returns {Object} Object with position and quaternion in Three.js format
 */
// export function cadToThree(pos, quat) {
//     return {
//         position: cadToThreePos(pos),
//         quaternion: cadToThreeQuat(quat)
//     };
// }

/**
 * Convert Three.js position and quaternion to CAD format
 * @param {number[]} pos - Three.js position [x, y, z]
 * @param {number[]} quat - Three.js quaternion [x, y, z, w]
 * @returns {Object} Object with position and quaternion in CAD format
 */
export function threeToCad(pos, quat) {
    return {
        position: threeToCadPos(pos),
        quaternion: threeToCadQuat(quat)
    };
} 

function toQuaternion(q) {
    return new Quaternion(q[0], q[1], q[2], q[3]);
}


// get a three quaternion from a cad quaternion
export function getThreeQuatFromCadQuat(q) {
    // q = cadToThreeQuat(q);
    return new Quaternion(q[1], q[2], q[3], q[0]);
}

// TODO: need to add support for multiple types of standards coming in.
// This function takes the CAD pos and quat defined origin,
// and tells you where to move the object to make it appear in the correct location.
export function getLocationFromCadOrigin(pos, quat) {
    
    // Create a quaternion for the inverse rotation
    const inverseQuat = toQuaternion(quat).clone().invert();
    
    // Apply the inverse transformation to find the origin
    // For a transformation T(pos, quat), the origin is at -inverseQuat * pos
    const originVector = new Vector3(...pos);
    const rotatedOriginVector = originVector.clone().applyQuaternion(inverseQuat);
    
    return {
        position: [-rotatedOriginVector.x, -rotatedOriginVector.y, -rotatedOriginVector.z],
        quaternion: inverseQuat.clone().multiply(rotationQuat) // TODO: this assumes a Z up standard for the meshes.
    };
}

export function getLocationFromCadOriginAndTfm(oriPos, oriQuat, tfmPos, tfmQuat) {
    const location = getLocationFromCadOrigin(oriPos, oriQuat);
    
    // Rotate the origin position vector by the transform quaternion
    const originVector = new Vector3(...location.position);
    const rotatedOriginVector = originVector.clone().applyQuaternion(toQuaternion(tfmQuat));
    
    return {
        position: [
            tfmPos[0] + rotatedOriginVector.x,
            tfmPos[1] + rotatedOriginVector.y,
            tfmPos[2] + rotatedOriginVector.z
        ],
        quaternion: toQuaternion(tfmQuat).clone().multiply(location.quaternion)
    };
}
