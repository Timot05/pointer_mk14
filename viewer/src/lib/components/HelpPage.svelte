<div class="help-page">
<div class="help-content">
    <h1>What is Dekal?</h1>
    <p>Dekal is an experimental constraint solver for Computer Aided Design.</p> <br />
    <p>Unlike conventional constraint solvers (such as D-Cubed), Dekal doesn't require you to define geometric interfaces explicitly. Instead, you define mathematical functions and the solver finds parameter values that make their outputs agree.</p>
    <br />
    <p>Take the following example:</p>
    <pre><code>let a = ? // a is unknown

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

    <h2>Why build Dekal?</h2>
    <p>In short, to provide a more stable and automated CAD workflow across part design, assembly design and product variant management.</p>
    <p>Constraint solvers are one of the two fundamental technologies in CAD, alongside the geometric kernel. Conventional constraint systems work by first placing an element, then constraining its position. If you add a hole for a fastener to a 3D model, for example, that change only affects the part itself.</p>
    <p>Downstream structures that depend on that model &mdash; such as an assembly &mdash; have no context for the new feature. You're forced to add the matching fastener manually, and to remove it if the hole disappears. Maintaining this consistency is tedious and error-prone, and can lead to supply chain issues.</p>
    <p>So let's fix it.</p>
    <p>Instead of defining elements directly, in Dekal you define functions that instantiate elements. Want to place holes in a part? Pass a hole specification to a function and it handles the rest.</p>
    <p>This has two key implications:</p>
    <ul>
        <li>The same function can instantiate elements on a part, in an assembly, or across design variants. Changing the function updates everything at once.</li>
        <li>Since it's just a function, it can also drive external data structures &mdash; a database, a PLM, or an ERP &mdash; keeping them in sync with the model definition automatically.</li>
    </ul>

    <h2>How does Dekal work?</h2>
    <p>Dekal takes the form of a programming language &mdash; the most expressive interface for the system described above.</p>
    <p>Specifically, Dekal is a stack-based, array-oriented, functional language with curried functions by default. It draws inspiration from OCaml, F# and Uiua.</p>

    <p><span class="bold">Why functional:</span> Functional languages map naturally onto the sequential, history-based editing models used in CAD. They're also a natural fit for the paradigm above &mdash; and they can express a wide range of design variants from just a few composable functions.</p>

    <p><span class="bold">Why stack-based:</span> Naming things is tedious. Instead of labeling every intermediate result, push it onto a stack and grab it when you need it.</p>

    <p><span class="bold">Why array-oriented:</span> Repeating the same operation is tedious. Put your elements in an array and transform them all with a single command.</p>

    <p><span class="bold">Why curried:</span> When you supply only some of a function's arguments, you get back a new function that accepts the rest.</p>
    <p>For example, imagine driving a hundred fasteners into a wall. Define a <code>drill</code> function that takes a torque, speed, tip, fastener and location:</p>
    <pre><code>let drill = fun torque speed tip fastener location ->
    // shoot the fastener
end</code></pre>
    <p>Would you really want to pass the same torque, speed and tip every time? With currying, you configure the drill once and reuse it:</p>
    <pre><code>let nb_hole = 100
let setup_drill = drill 1nm 100rad/s torx // setup the drill once
scan id (repeat (tx 0.1 origin) nb_hole) origin // 100 hole locations
map setup_drill (repeat fastener nb_hole) // 100 drills with fasteners
zip_with pop pop // use all the drills on all the holes</code></pre>
<p>Neat.</p>

    <h2>Functions</h2>

    <h3>Constants</h3>
    <dl>
        <dt><code>origin</code></dt>
        <dd>The root reference frame (identity SE(3) transform). Starting point for all kinematic chains. Also aliased as <code>ori</code>.</dd>

        <dt><code>rot</code></dt>
        <dd>The identity SO(3) rotation.</dd>

        <dt><code>PI</code></dt>
        <dd>The mathematical constant &pi; (3.14159...).</dd>
    </dl>

    <h3>Translation</h3>
    <dl>
        <dt><code>t &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd>Translate along the X-axis. Use <code>!</code> or <code>!0.5</code> for a free variable (with optional initial value). Also aliased as <code>tx</code>.</dd>

        <dt><code>t1 &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd>Translate along the Y-axis. Also aliased as <code>ty</code>.</dd>

        <dt><code>t2 &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd>Translate along the Z-axis. Also aliased as <code>tz</code>.</dd>

        <dt><code>txy [a; b] &lt;pose&gt;</code></dt>
        <dd>Apply two translations along X and Y (2 DOF). Each element can be a constant or <code>!</code> for free.</dd>

        <dt><code>txyz [a; b; c] &lt;pose&gt;</code></dt>
        <dd>Apply three translations along X, Y, and Z (3 DOF). Each element can be a constant or <code>!</code> for free.</dd>
    </dl>

    <h3>Relative Translation</h3>
    <dl>
        <dt><code>along &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd>Translate along the "along" axis of the previous operation.</dd>

        <dt><code>across &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd>Translate along the "across" axis of the previous operation.</dd>

        <dt><code>through &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd>Translate along the "through" axis of the previous operation.</dd>

        <dt><code>radial &lt;angle&gt; &lt;distance&gt; &lt;pose&gt;</code></dt>
        <dd>Translate in the perpendicular plane at a given angle. Direction is <code>cos(angle)*across + sin(angle)*through</code>.</dd>
    </dl>

    <h3>Rotation</h3>
    <dl>
        <dt><code>r &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd>Rotate around the X-axis. Use <code>!</code> or <code>!1.57</code> for a free variable (with optional initial value). Also aliased as <code>rx</code>.</dd>

        <dt><code>r1 &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd>Rotate around the Y-axis. Also aliased as <code>ry</code>.</dd>

        <dt><code>r2 &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd>Rotate around the Z-axis. Also aliased as <code>rz</code>.</dd>

        <dt><code>ra [x; y; z] &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd>Rotate around an arbitrary axis. The axis is normalized automatically. Works on both rotations and poses.</dd>

        <dt><code>one_dof_rotation &lt;x&gt; &lt;y&gt; &lt;z&gt; &lt;pose&gt;</code></dt>
        <dd>Rotate around a custom axis <code>[x, y, z]</code> with an internal free angle variable.</dd>

        <dt><code>rxy [a; b] &lt;pose&gt;</code></dt>
        <dd>Apply two rotations around X and Y (2 DOF). Each element can be a constant or <code>!</code> for free.</dd>

        <dt><code>rxyz [a; b; c] &lt;pose&gt;</code></dt>
        <dd>Apply three rotations around X, Y, and Z (full 3-DOF rotation). Each element can be a constant or <code>!</code> for free.</dd>
    </dl>

    <h3>Relative Rotation</h3>
    <dl>
        <dt><code>ralong &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd>Rotate around the "along" axis of the previous operation.</dd>

        <dt><code>racross &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd>Rotate around the "across" axis of the previous operation.</dd>

        <dt><code>rthrough &lt;angle&gt; &lt;pose&gt;</code></dt>
        <dd>Rotate around the "through" axis of the previous operation.</dd>
    </dl>

    <h3>Curved Motion</h3>
    <dl>
        <dt><code>tangent_arc &lt;radius&gt; &lt;sweep&gt; &lt;pose&gt;</code></dt>
        <dd>Create a circular arc leaving along local X, curving in the XY plane. Takes a radius and sweep angle.</dd>
    </dl>

    <h3>Variables</h3>
    <dl>
        <dt><code>! &lt;initial&gt;</code></dt>
        <dd>Create a free variable for the solver. Optional initial value (e.g. <code>!0.5</code>). Free variables appear as solver DOFs.</dd>

        <dt><code>? &lt;initial&gt;</code></dt>
        <dd>Create an unknown (hidden) variable. Like <code>!</code> but does not appear in model output &mdash; used for internal constraints. Also available as <code>unknown</code>.</dd>
    </dl>

    <h3>Constraints &amp; Solving</h3>
    <dl>
        <dt><code>collapse &lt;a&gt; &lt;b&gt;</code></dt>
        <dd>Hard constraint: forces two values to be equal. Works on scalars, rotations, translations, and poses.</dd>

        <dt><code>try_collapse &lt;a&gt; &lt;b&gt;</code></dt>
        <dd>Soft constraint: minimizes the difference between two values without requiring exact equality.</dd>

        <dt><code>solve ()</code></dt>
        <dd>Run the constraint solver on the current system.</dd>

        <dt><code>show &lt;root&gt; [controls]</code></dt>
        <dd>Render the kinematic tree rooted at a pose. Pass a list of named variables to make them interactive controls, or an empty list.</dd>

        <dt><code>show &lt;root&gt; &lt;camera&gt; [controls]</code></dt>
        <dd>Same as above but with a custom camera pose.</dd>

        <dt><code>solve_load [dofs]</code></dt>
        <dd>Run the load solver (virtual work principle) for the given DOFs. Computes reaction forces for constraints.</dd>

        <dt><code>active &lt;force&gt; &lt;dof&gt;</code></dt>
        <dd>Annotate a DOF with an active force for use with <code>solve_load</code>. Returns the DOF unchanged.</dd>
    </dl>

    <h3>Math</h3>
    <dl>
        <dt><code>sin &lt;x&gt;</code></dt>
        <dd>Sine of a scalar.</dd>

        <dt><code>cos &lt;x&gt;</code></dt>
        <dd>Cosine of a scalar.</dd>

        <dt><code>log &lt;value&gt;</code></dt>
        <dd>Natural logarithm of a scalar. On a rotation, returns a 3-element list (SO(3) log map). On a pose, returns a 6-element list.</dd>

        <dt><code>exp &lt;value&gt;</code></dt>
        <dd>Exponential of a scalar. On a 3-element list, returns a rotation (SO(3) exp map). On a 6-element list, returns a pose (SE(3) exp).</dd>

        <dt><code>angle &lt;value&gt;</code></dt>
        <dd>Extract the rotation angle magnitude from a rotation or pose.</dd>

        <dt><code>distance &lt;value&gt;</code></dt>
        <dd>Compute the Euclidean distance of the translation component of a translation or pose.</dd>

        <dt><code>translation &lt;value&gt;</code></dt>
        <dd>Extract the pure translation component from a pose or translation.</dd>
    </dl>

    <h3>Arithmetic</h3>
    <dl>
        <dt><code>+</code> <code>-</code> <code>*</code> <code>/</code></dt>
        <dd>Binary arithmetic operators. Used with parentheses: <code>(a + b)</code>, <code>(a * b)</code>, etc.</dd>
    </dl>

    <h3>Output &amp; Visualization</h3>
    <dl>
        <dt><code>printfn &lt;value&gt;</code></dt>
        <dd>Print a value to the output. Works with scalars, strings, lists, tuples, and poses. Strings support markdown.</dd>

        <dt><code>plot &lt;data&gt;</code></dt>
        <dd>Plot data. Accepts a list of 2D or 3D tuples, or a grid for surface plots. Optionally takes a label list as first argument: <code>plot [labels] [data]</code>.</dd>

        <dt><code>animate &lt;function&gt; &lt;steps&gt;</code></dt>
        <dd>Animate by calling a function with <code>t</code> values from 0 to 1 over the given number of steps.</dd>

        <dt><code>range &lt;start&gt; &lt;end&gt; &lt;count&gt;</code></dt>
        <dd>Generate a list of <code>count</code> linearly-spaced numbers from <code>start</code> to <code>end</code> (inclusive).</dd>

        <dt><code>mesh &lt;url&gt; &lt;pose&gt;</code></dt>
        <dd>Attach a mesh file (glTF URL) to a pose node.</dd>
    </dl>

    <h3>Geometry (SDF)</h3>
    <dl>
        <dt><code>sphere &lt;radius&gt;</code></dt>
        <dd>Create a sphere shape.</dd>

        <dt><code>cube &lt;side&gt;</code></dt>
        <dd>Create a cube shape.</dd>

        <dt><code>cylinder &lt;radius&gt; &lt;height&gt;</code></dt>
        <dd>Create a cylinder shape.</dd>

        <dt><code>union &lt;a&gt; &lt;b&gt;</code></dt>
        <dd>Boolean union of two shapes.</dd>

        <dt><code>intersection &lt;a&gt; &lt;b&gt;</code></dt>
        <dd>Boolean intersection of two shapes.</dd>

        <dt><code>difference &lt;a&gt; &lt;b&gt;</code></dt>
        <dd>Boolean difference: <code>a</code> minus <code>b</code>.</dd>

        <dt><code>geometry &lt;shape&gt; &lt;pose&gt;</code></dt>
        <dd>Attach an inline SDF geometry to a pose for rendering.</dd>
    </dl>

    <h3>Stack Operations</h3>
    <dl>
        <dt><code>dup</code></dt>
        <dd>Duplicate the top of the stack.</dd>

        <dt><code>pop</code></dt>
        <dd>Pop the top of the stack and return it (used inside expressions). Also written as <code>.</code></dd>

        <dt><code>swap</code></dt>
        <dd>Swap the top two stack elements.</dd>

        <dt><code>rotate</code></dt>
        <dd>Rotate the top three stack elements: <code>[a, b, c]</code> becomes <code>[c, a, b]</code>.</dd>
    </dl>

    <h3>List Operations</h3>
    <dl>
        <dt><code>len &lt;list&gt;</code></dt>
        <dd>Return the number of elements in a list.</dd>

        <dt><code>head &lt;list&gt;</code></dt>
        <dd>Return the first element of a list. Also aliased as <code>first</code>.</dd>

        <dt><code>last &lt;list&gt;</code></dt>
        <dd>Return the last element of a list.</dd>

        <dt><code>tail &lt;list&gt;</code></dt>
        <dd>Return all elements except the first.</dd>

        <dt><code>nth &lt;index&gt; &lt;list&gt;</code></dt>
        <dd>Return the element at a given index (0-based).</dd>

        <dt><code>rev &lt;list&gt;</code></dt>
        <dd>Reverse a list.</dd>

        <dt><code>drop &lt;n&gt; &lt;list&gt;</code></dt>
        <dd>Drop the first <code>n</code> elements from a list.</dd>

        <dt><code>cons &lt;elem&gt; &lt;list&gt;</code></dt>
        <dd>Prepend an element to a list.</dd>

        <dt><code>snoc &lt;elem&gt; &lt;list&gt;</code></dt>
        <dd>Append an element to a list.</dd>

        <dt><code>join &lt;list_a&gt; &lt;list_b&gt;</code></dt>
        <dd>Concatenate two lists.</dd>

        <dt><code>repeat &lt;count&gt; &lt;value&gt;</code></dt>
        <dd>Create a list with <code>count</code> copies of <code>value</code>.</dd>
    </dl>

    <h3>Higher-Order Functions</h3>
    <dl>
        <dt><code>map &lt;f&gt; &lt;list&gt;</code></dt>
        <dd>Apply a function to every element in a list.</dd>

        <dt><code>flat_map &lt;f&gt; &lt;list&gt;</code></dt>
        <dd>Apply a function to every element and flatten the resulting lists.</dd>

        <dt><code>fold &lt;f&gt; &lt;initial&gt; &lt;list&gt;</code></dt>
        <dd>Left fold (reduce) over a list using a curried binary function.</dd>

        <dt><code>scan &lt;f&gt; &lt;initial&gt; &lt;list&gt;</code></dt>
        <dd>Like <code>fold</code>, but returns all intermediate accumulated values.</dd>

        <dt><code>zip_with &lt;f&gt; &lt;list_a&gt; &lt;list_b&gt;</code></dt>
        <dd>Combine two lists element-wise using a curried binary function.</dd>

        <dt><code>id &lt;x&gt;</code></dt>
        <dd>Identity function. Returns its argument unchanged.</dd>
    </dl>

    <h3>Language</h3>
    <dl>
        <dt><code>let &lt;name&gt; = &lt;expr&gt;</code></dt>
        <dd>Bind a value to a name.</dd>

        <dt><code>fun &lt;args&gt; -&gt; &lt;body&gt; end</code></dt>
        <dd>Define an anonymous function (lambda). All functions are curried by default.</dd>

        <dt><code>&lt;expr&gt; |&gt; &lt;f&gt;</code></dt>
        <dd>Pipe operator: passes the left-hand value as an argument to the right-hand function.</dd>

        <dt><code>&lt;f&gt; &gt;&gt; &lt;g&gt;</code></dt>
        <dd>Compose operator: creates a new function that applies <code>f</code> then <code>g</code>.</dd>
    </dl>
</div>
</div>

<style>
    .help-page {
        flex: 1;
        overflow-y: auto;
    }

    .help-content {
        max-width: 48rem;
        margin: 0 auto;
        padding: 2rem;
    }

    h1 {
        font-size: 1.5rem;
        font-weight: bold;
        margin-bottom: 1rem;
        color: var(--text-primary);
    }

    h2 {
        font-size: 1.25rem;
        font-weight: bold;
        margin-top: 2.5rem;
        margin-bottom: 1.25rem;
        color: var(--text-primary);
    }

    h3 {
        font-size: 0.875rem;
        font-weight: bold;
        color: var(--text-secondary);
        margin-top: 1.5rem;
        margin-bottom: 0.5rem;
        border-bottom: 1px solid var(--border);
        padding-bottom: 0.25rem;
    }

    p {
        color: var(--text-secondary);
        line-height: 1.625;
        margin-top: 1rem;
    }

    p:first-of-type {
        margin-top: 0;
    }

    .bold {
        font-weight: bold;
        color: var(--text-primary);
    }

    ul {
        list-style: disc;
        margin-left: 1.5rem;
        margin-top: 0.5rem;
        color: var(--text-secondary);
        line-height: 1.625;
    }

    ul li + li {
        margin-top: 0.5rem;
    }

    pre {
        background: var(--bg-surface);
        border-radius: 0.25rem;
        padding: 1rem;
        margin: 1rem 0;
        font-size: 0.875rem;
        font-family: 'IBM Plex Mono', monospace;
        line-height: 1.625;
        overflow-x: auto;
        color: var(--text-primary);
    }

    code {
        background: var(--bg-surface);
        padding: 0.125rem 0.25rem;
        border-radius: 0.125rem;
        font-size: 0.75rem;
        font-family: 'IBM Plex Mono', monospace;
        color: var(--text-primary);
    }

    pre code {
        background: none;
        padding: 0;
        font-size: inherit;
    }

    dt {
        margin-top: 0.625rem;
        font-weight: bold;
    }

    dt code {
        font-size: 0.875rem;
        padding: 0.125rem 0.375rem;
    }

    dd {
        margin-top: 0.125rem;
        margin-left: 1.25rem;
        color: var(--text-secondary);
        font-size: 0.875rem;
        line-height: 1.625;
    }
</style>
