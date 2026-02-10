<div class="flex-1 overflow-y-auto">
<div class="max-w-3xl mx-auto px-8 py-8">
    <h1 class="text-2xl font-bold mb-4">What is Dekal?</h1>
    <p class="text-gray-500 leading-relaxed">Dekal is an experimental constraint solver for Computer Aided Design.</p> <br />
    <p class="text-gray-500 leading-relaxed">Unlike conventional constraint solvers (such as D-Cubed), Dekal doesn't require you to define geometric interfaces explicitly. Instead, you define mathematical functions and the solver finds parameter values that make their outputs agree.</p>
    <br />
    <p class="text-gray-500 leading-relaxed">Take the following example:</p>
    <pre class="bg-[#F5F0E4] rounded p-4 my-4 text-sm font-['IBM_Plex_Mono',monospace] leading-relaxed overflow-x-auto"><code>let a = ? // a is unknown

// define a translation of a units along the x-axis
let translation_a = tx a origin

let b = 1.0 // b is a constant

// define a translation of b units along the x-axis
let translation_b = tx b origin

// constrain the two translations to be equal to each other
collapse translation_a translation_b

solve () // solve the system

printfn a
// = 0.9999999999775966 - the solver finds the value a to satisfy the constraint (or at least tries to get very close...)</code></pre>

    <h2 class="text-xl font-bold mt-10 mb-5">Why build Dekal?</h2>
    <p class="text-gray-500 leading-relaxed">In short, to provide a more stable and automated CAD workflow across part design, assembly design and product variant management.</p>
    <p class="text-gray-500 leading-relaxed mt-4">Constraint solvers are one of the two fundamental technologies in CAD, alongside the geometric kernel. Conventional constraint systems work by first placing an element, then constraining its position. If you add a hole for a fastener to a 3D model, for example, that change only affects the part itself.</p>
    <p class="text-gray-500 leading-relaxed mt-4">Downstream structures that depend on that model &mdash; such as an assembly &mdash; have no context for the new feature. You're forced to add the matching fastener manually, and to remove it if the hole disappears. Maintaining this consistency is tedious and error-prone, and can lead to supply chain issues.</p>
    <p class="text-gray-500 leading-relaxed mt-4">So let's fix it.</p>
    <p class="text-gray-500 leading-relaxed mt-4">Instead of defining elements directly, in Dekal you define functions that instantiate elements. Want to place holes in a part? Pass a hole specification to a function and it handles the rest.</p>
    <p class="text-gray-500 leading-relaxed mt-4">This has two key implications:</p>
    <ul class="list-disc ml-6 mt-2 text-gray-500 leading-relaxed space-y-2">
        <li>The same function can instantiate elements on a part, in an assembly, or across design variants. Changing the function updates everything at once.</li>
        <li>Since it's just a function, it can also drive external data structures &mdash; a database, a PLM, or an ERP &mdash; keeping them in sync with the model definition automatically.</li>
    </ul>

    <h2 class="text-xl font-bold mt-10 mb-5">How does Dekal work?</h2>
    <p class="text-gray-500 leading-relaxed">Dekal takes the form of a programming language &mdash; the most expressive interface for the system described above.</p>
    <p class="text-gray-500 leading-relaxed mt-4">Specifically, Dekal is a stack-based, array-oriented, functional language with curried functions by default. It draws inspiration from OCaml, APL, J and Uiua.</p>

    <p class="text-gray-500 leading-relaxed mt-4"><span class="font-bold text-gray-700">Why functional:</span> Functional languages map naturally onto the sequential, history-based editing models used in CAD. They're also a natural fit for the paradigm above &mdash; and they can express a wide range of design variants from just a few composable functions.</p>

    <p class="text-gray-500 leading-relaxed mt-4"><span class="font-bold text-gray-700">Why stack-based:</span> Naming things is tedious. Instead of labeling every intermediate result, push it onto a stack and grab it when you need it.</p>

    <p class="text-gray-500 leading-relaxed mt-4"><span class="font-bold text-gray-700">Why array-oriented:</span> Repeating the same operation is tedious. Put your elements in an array and transform them all with a single command.</p>

    <p class="text-gray-500 leading-relaxed mt-4"><span class="font-bold text-gray-700">Why curried:</span> When you supply only some of a function's arguments, you get back a new function that accepts the rest.</p>
    <p class="text-gray-500 leading-relaxed mt-4">For example, imagine driving a hundred fasteners into a wall. Define a <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">drill</code> function that takes a torque, speed, tip, fastener and location:</p>
    <pre class="bg-[#F5F0E4] rounded p-4 my-4 text-sm font-['IBM_Plex_Mono',monospace] leading-relaxed overflow-x-auto"><code>let drill = fun torque speed tip fastener location ->
    // shoot the fastener
end</code></pre>
    <p class="text-gray-500 leading-relaxed mt-4">Would you really want to pass the same torque, speed and tip every time? With currying, you configure the drill once and reuse it:</p>
    <pre class="bg-[#F5F0E4] rounded p-4 my-4 text-sm font-['IBM_Plex_Mono',monospace] leading-relaxed overflow-x-auto"><code>let nb_hole = 100
let setup_drill = drill 1nm 100rad/s torx // setup the drill once
scan id (repeat (tx 0.1 origin) nb_hole) origin // 100 hole locations
map setup_drill (repeat fastener nb_hole) // 100 drills with fasteners
zip_with pop pop // use all the drills on all the holes</code></pre>
<p class="text-gray-500 leading-relaxed mt-4">Neat.</p>

    <h2 class="text-xl font-bold mt-10 mb-5">Functions</h2>

    <h3 class="text-sm font-bold text-gray-500 mt-6 mb-2 border-b border-[#D5D0C4] pb-1">Origin</h3>
    <dl>
        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">origin</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">The root reference frame. Starting point for all kinematic chains. Also aliased as <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">ori</code>.</dd>
    </dl>

    <h3 class="text-sm font-bold text-gray-500 mt-6 mb-2 border-b border-[#D5D0C4] pb-1">Translation</h3>
    <dl>
        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">tx &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Translate along the X-axis by a fixed distance.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">ty &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Translate along the Y-axis by a fixed distance.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">tz &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Translate along the Z-axis by a fixed distance.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">txfree &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Translate along X with an automatically created free variable for the distance.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">tyfree &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Translate along Y with an automatically created free variable for the distance.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">tzfree &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Translate along Z with an automatically created free variable for the distance.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">linear_translation &lt;x&gt; &lt;y&gt; &lt;z&gt; &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Translate along a custom axis <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">[x, y, z]</code> by a given distance. Curried — can be partially applied.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">two_dof_translation &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Apply two free-variable translations (2 degrees of freedom).</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">three_dof_translation &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Apply three free-variable translations (3 degrees of freedom).</dd>
    </dl>

    <h3 class="text-sm font-bold text-gray-500 mt-6 mb-2 border-b border-[#D5D0C4] pb-1">Rotation</h3>
    <dl>
        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">rx &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Rotate around the X-axis by a fixed angle (radians).</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">ry &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Rotate around the Y-axis by a fixed angle (radians).</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">rz &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Rotate around the Z-axis by a fixed angle (radians).</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">rxfree &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Rotate around X with an automatically created free variable for the angle.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">ryfree &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Rotate around Y with an automatically created free variable for the angle.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">rzfree &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Rotate around Z with an automatically created free variable for the angle.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">one_dof_rotation &lt;x&gt; &lt;y&gt; &lt;z&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Rotate around a custom axis <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">[x, y, z]</code> with a free angle variable. Curried.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">two_dof_rotation &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Apply two free-variable rotations (2 degrees of freedom).</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">three_dof_rotation &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Apply three free-variable rotations (full 3-DOF rotation).</dd>
    </dl>

    <h3 class="text-sm font-bold text-gray-500 mt-6 mb-2 border-b border-[#D5D0C4] pb-1">Constraints &amp; Solving</h3>
    <dl>
        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">collapse &lt;target&gt; &lt;pose&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Constrain two poses to meet at the same position. Used to close kinematic loops.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">unknown ()</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Create an explicit free variable. Shorthand: <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">?</code></dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">solve ()</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Run the constraint solver on the current system using gradient descent.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">show &lt;[variables]&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Solve and display the 3D model. Pass an empty list for no controls (<code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">show []</code>) or a list of named variables to make them interactive (<code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">show [kneePitch]</code>).</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">printfn &lt;value&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Print a value to the output. Works with scalars, lists, tuples, and poses.</dd>
    </dl>

    <h3 class="text-sm font-bold text-gray-500 mt-6 mb-2 border-b border-[#D5D0C4] pb-1">Stack Operations</h3>
    <dl>
        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">dup</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Duplicate the top of the stack.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">drop</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Discard the top of the stack.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">swap</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Swap the top two stack elements.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">rotate</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Rotate the top three stack elements: <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">[a, b, c]</code> becomes <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">[c, a, b]</code>.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">.</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Pop the top of the stack (used inside expressions).</dd>
    </dl>

    <h3 class="text-sm font-bold text-gray-500 mt-6 mb-2 border-b border-[#D5D0C4] pb-1">List Operations</h3>
    <dl>
        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">len &lt;list&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Return the number of elements in a list.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">head &lt;list&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Return the first element of a list.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">tail &lt;list&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Return all elements except the first.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">nth &lt;list&gt; &lt;index&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Return the element at a given index (0-based).</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">map &lt;function&gt; &lt;list&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Apply a function to every element in a list.</dd>

        <dt class="mt-2.5 font-bold"><code class="bg-[#F5F0E4] px-1.5 py-0.5 rounded text-sm font-['IBM_Plex_Mono',monospace]">fold &lt;function&gt; &lt;initial&gt; &lt;list&gt;</code></dt>
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Reduce a list to a single value using a curried binary function.</dd>
    </dl>
</div>
</div>
