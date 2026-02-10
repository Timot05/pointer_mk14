<div class="flex-1 overflow-y-auto">
<div class="max-w-3xl mx-auto px-8 py-8">
    <h1 class="text-2xl font-bold mb-4">What is Dekal?</h1>
    <p class="text-gray-500 leading-relaxed">Dekal is an experimental constraint solver for Computer Aided Design. </p> <br />
    <p class="text-gray-500 leading-relaxed">With Dekal, one doesn't define interfaces explicitly in the same way that conventional constraint solvers do (see D-Cubed for example). Instead, one defines multiple mathematical functions and the solver finds a set of parameters so that the output of each function is equal to each other. </p>
    <br />
    <p class="text-gray-500 leading-relaxed">Take the following example:</p>
    <pre class="bg-[#F5F0E4] rounded p-4 my-4 text-sm font-['IBM_Plex_Mono',monospace] leading-relaxed overflow-x-auto"><code>let a = ? // a is unknown
tx a origin // define a translation of a units along the x-axis

let b = 1.0 // b is a constant
tx b origin // define a translation of b units along the x-axis

collapse pop pop // constrain the two translations to be equal to each other
solve () // solve the system

printfn a // = 0.9999999999775966 - the solver finds the value a to satisfy the constraint</code></pre>

    <h1 class="text-lg font-bold mt-10 mb-5">Why build dekal?</h1>
    In short, to provide a more stable and automated Computer Aided Design workflow accross part design, assembly design and product variant management.

    Constraint solvers are one of the two fundamental technologies used in Computer Aided Design together with the kernel.
    Conventional constraint system work by first defining the precense of an element and later constraining that element in position. This means that if you add an element to a 3D model - a hole for a fastener in a given location for example - it will only affects the design of the model.
    However, the downstream structures that depend on that model, such as an assembly, will have no context as to what to do with that new feature. One will be forced to add the fastener manually as well as remove the fastener if that hoel feature was to disappear.
    Maintaining this consistency is particulary annoying when working in CAD and can lead to supply chain issues.

    So let's fix it.

    In oposition to conventional constraint system where one defines the precense of an element, in Dekal one defines functions that will themselves instantiate the elements. Let's say you want to instantiate one or multiple holes in a part, you pass that hole to a function and it will take care of instantiating the holes where they need to be.
    This has two core implications: 
    first, you can use that same function to instantiate elements on a part, on an assembly or in a design variant. And mutating that function will affect both instantly and effortlessly. 
    But second, since this process is a function, it can also be used to mutate a data structure that might be something else than CAD, like a database, a PLM or an ERP for example, and make sure that this data structure stays in sync with the model definition.

    <h1 class="text-lg font-bold mt-10 mb-5">How does Dekal work?</h1>

    Dekal takes the form of a programing language, since that is the most powerful interface to implement the system described above. 
    In particular, Dekal is a stack based array functional programing language and uses curried functions by default. It takes inspiration from languages like OCaml, APL, J and Uiua. Dekal is curried by deafult
    Let's go over each one of those characteristics and explain why they were chosen:
    Functional: Functional programing language are already pretty similar to the "timeline" based editing models conventionaly used in CAD program. Functional languages are also directly compatible with the paradigm described above.
    Lastly, functional language have an ability to describe a wide range of design variants from just a few functions as opposed to an Object oriented programing language counterpart.
    
    Stack based: Naming things is annoying. So instead of giving all your variable and elements a name, just put them on a stack and fetch them once you need them again.

    Array: Doing the same thing multiple times is annoying. So just toss all your elements in an array and mutate them all at once with a single command.

    Curried: Curried functions means that you if you partially define the input parameters to a function, that function will return another function that only takes the remaining parameters as inputs.
    For example, let's say you were using a drill to shoot one hundred fasterners into a wall. To do that, let's define a `drill` function that takes a torque setting, a speed setting, a tip setting, a fastener and a location as parameter, so:
    <code>
        let drill = fun torque speed tip fastener location ->
            // shoot the fastener
        end
    </code>
    wouldn't it be annoying if you had to reset the parameters every single time you shot the fastner? With a curried language, you don't need to:
    <code>
        let nb_hole = 100
        let setup_drill = drill 1nm 100rad/s torx // here we setup the drill function once
        scan id (repeat (tx 0.1 origin) nb_hole) origin // this is a list of 100 hole locations offset from the origin
        map setup_drill (repeat fastener nb_hole) // this is a list of 100 drills with a given fastener attached to it
        zip_with pop pop // use all the drills on all the holes 
    </code>
    Currying is awesome.

    <h2 class="text-lg font-bold mt-10 mb-5">Functions</h2>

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
        <dd class="mt-0.5 ml-5 text-gray-500 text-sm leading-relaxed">Solve and display the 3D model. Pass a list of named variables (e.g. <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">show [kneePitch]</code>) to make them interactive controls, or <code class="bg-[#F5F0E4] px-1 rounded text-xs font-['IBM_Plex_Mono',monospace]">show ()</code> for no controls.</dd>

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
