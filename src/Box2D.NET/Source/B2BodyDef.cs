// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-FileCopyrightText: 2025 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Numerics;

namespace Box2D.NET
{
    /// <summary>
    /// A body definition holds all the data needed to construct a rigid body.
    /// You can safely re-use body definitions. Shapes are added to a body after construction.
    /// Body definitions are temporary objects used to bundle creation parameters.
    /// Must be initialized using b2DefaultBodyDef().
    /// @ingroup body
    /// </summary>
    public struct B2BodyDef
    {
        /// <summary>
        /// The body type: static, kinematic, or dynamic.
        /// </summary>
        public B2BodyType type;

        /// <summary>
        /// The initial world position of the body. Bodies should be created with the desired position.
        /// @note Creating bodies at the origin and then moving them nearly doubles the cost of body creation, especially
        /// if the body is moved after shapes have been added.
        /// </summary>
        public B2Pos position;

        /// <summary>
        /// The initial world rotation of the body. Use b2MakeRot() if you have an angle.
        /// </summary>
        public B2Rot rotation;

        /// <summary>
        /// The initial linear velocity of the body's origin. Usually in meters per second.
        /// @warning When shapes are added the center of mass may be offset from the body origin. The center of mass
        /// velocity is calculated to keep the body origin velocity fixed at this value. They will differ if the body has
        /// non-zero angular velocity.
        /// </summary>
        public Vector2 linearVelocity;

        /// <summary>
        /// The initial angular velocity of the body. Radians per second.
        /// </summary>
        public float angularVelocity;

        /// <summary>
        /// Linear damping is used to reduce the linear velocity. The damping parameter
        /// can be larger than 1 but the damping effect becomes sensitive to the
        /// time step when the damping parameter is large.
        /// Generally linear damping is undesirable because it makes objects move slowly
        /// as if they are floating.
        /// </summary>
        public float linearDamping;

        /// <summary>
        /// Angular damping is used to reduce the angular velocity. The damping parameter
        /// can be larger than 1.0f but the damping effect becomes sensitive to the
        /// time step when the damping parameter is large.
        /// Angular damping can be use slow down rotating bodies.
        /// </summary>
        public float angularDamping;

        /// <summary>
        /// Scale the gravity applied to this body. Non-dimensional.
        /// </summary>
        public float gravityScale;

        /// <summary>
        /// Sleep speed threshold, default is 0.05 meters per second
        /// </summary>
        public float sleepThreshold;

        /// <summary>
        /// Continuous collision safety factor. The solver only uses continuous collision if there is a
        /// risk of tunneling. If the body is moving fast enough to risk tunneling then it is considered a "fast body".
        /// This improves performance and prevents movement hitches. If a body moving N meter risks tunneling, then the
        /// body will be considered fast if it moves more than a safetyFactor times N meters over one full time step.
        /// Non-dimensional. Recommended range [0.01, 0.5]. Default is 0.5 for high performance with low tunneling risk.
        /// </summary>
        public float safetyFactor;

        /// <summary>
        /// Optional body name for debugging. Up to B2_NAME_LENGTH characters
        /// </summary>
        public string name;

        /// <summary>
        /// Use this to store application specific body data.
        /// </summary>
        public B2UserData userData;
        
        /// <summary>
        /// Fully lock the rotation of this body by setting the inverse rotational inertia to zero. This also
        /// keeps the angular velocity at zero. The main inertia value is not affected.
        /// </summary>
        public bool fixedRotation;

        /// <summary>
        /// Set this flag to false if this body should never fall asleep.
        /// </summary>
        public bool enableSleep;

        /// <summary>
        /// Is this body initially awake or sleeping?
        /// </summary>
        public bool isAwake;

        /// <summary>
        /// Treat this body as a high speed object that performs continuous collision detection
        /// against dynamic and kinematic bodies, but not other bullet bodies.
        /// @warning Bullets should be used sparingly. They are not a solution for general dynamic-versus-dynamic
        /// continuous collision. They do not guarantee accurate collision if both bodies are fast moving because
        /// the bullet does a continuous check after all non-bullet bodies have moved. You could get unlucky and have
        /// the bullet body end a time step very close to a non-bullet body and the non-bullet body then moves over
        /// the bullet body. In continuous collision, initial overlap is ignored to avoid freezing bodies in place.
        /// I do not recommend using them for game projectiles if precise collision timing is needed. Instead consider
        /// using a ray or shape cast. You can use a marching ray or shape cast for projectile that moves over time.
        /// If you want a fast moving projectile to collide with a fast moving target, you need to consider the relative
        /// movement in your ray or shape cast. This is out of the scope of Box2D.
        /// So what are good use cases for bullets? Pinball games or games with dynamic containers that hold other objects.
        /// It should be a use case where it doesn't break the game if there is a collision missed, but having them
        /// captured improves the quality of the game.
        /// </summary>
        public bool isBullet;
        
        /// <summary>
        /// Used to disable a body. A disabled body does not move or collide.
        /// </summary>
        public bool isEnabled;

        /// <summary>
        /// This allows this body to bypass rotational speed limits. Should only be used
        /// for circular objects, like wheels.
        /// </summary>
        public bool allowFastRotation;

        /// <summary>
        /// Enable contact recycling. True by default. Leaving this enabled improves performance
        /// but may lead to ghost collision that should be avoided on characters.
        /// </summary>
        public bool enableContactRecycling;

        /// <summary>
        /// Used internally to detect a valid definition. DO NOT SET.
        /// </summary>
        public int internalValue;
    }
}
