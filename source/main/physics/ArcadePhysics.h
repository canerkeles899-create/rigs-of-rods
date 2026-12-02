    { // ARCADE-BASLA
        struct ArcState
        {
            bool init = false;
            int id = -1;
            Vector3 pivot = Vector3::ZERO;
            Vector3 vel = Vector3::ZERO;
            float yaw = 0.f;
            float steer = 0.f;
            float ride = 0.f;
            Quaternion tilt = Quaternion::IDENTITY;
            std::vector<Vector3> local;
        };
        static ArcState s;

        // ---- AYARLAR ----
        const float MAX_FWD_SPEED = 28.f;
        const float MAX_REV_SPEED = 8.f;
        const float ACCEL         = 9.f;
        const float BRAKE         = 16.f;
        const float REVERSE_ACCEL = 5.f;
        const float DRAG          = 0.35f;
        const float GRIP          = 2.2f;  // kucuk = kumda daha cok kayar
        const float STEER_RATE    = 1.6f;
        const float STEER_SMOOTH  = 8.f;
        const float STEER_SIGN    = 1.f;   // ters donerse -1 yap
        const float SLOPE_FACTOR  = 0.6f;
        const float TILT_SMOOTH   = 8.f;
        const float HEIGHT_SMOOTH = 20.f;

        const float dt = m_physics_steps * PHYSICS_DT;
        const ActorPtr& player = App::GetGameContext()->GetPlayerActor();
        auto terrain = App::GetGameContext()->GetTerrain();
        if (player != nullptr && terrain != nullptr && dt > 0.f)
        {
            Actor* a = player.GetRef();

            auto initState = [&]()
            {
                const int n = a->ar_num_nodes;
                Vector3 sum = Vector3::ZERO;
                for (int i = 0; i < n; i++)
                    sum += a->ar_nodes[i].AbsPosition;
                s.pivot = sum / (float)std::max(1, n);

                Vector3 fwd = a->GetCameraDir();
                fwd.y = 0.f;
                if (fwd.squaredLength() < 1e-6f)
                    fwd = Vector3::UNIT_Z;
                fwd.normalise();

                const float yaw0 = std::atan2(fwd.x, fwd.z);
                const Quaternion unyaw(Radian(-yaw0), Vector3::UNIT_Y);

                s.local.resize(n);
                float minY = 1e9f;
                for (int i = 0; i < n; i++)
                {
                    s.local[i] = unyaw * (a->ar_nodes[i].AbsPosition - s.pivot);
                    minY = std::min(minY, s.local[i].y);
                }
                s.ride = -minY;
                s.yaw = yaw0;
                s.vel = Vector3::ZERO;
                s.steer = 0.f;
                s.tilt = Quaternion::IDENTITY;
                s.id = (int)a->ar_instance_id;
                s.init = true;
            };

            if (!s.init || s.id != (int)a->ar_instance_id || (int)s.local.size() != a->ar_num_nodes)
            {
                initState();
            }
            else
            {
                Vector3 avg = Vector3::ZERO;
                for (int i = 0; i < a->ar_num_nodes; i++)
                    avg += a->ar_nodes[i].AbsPosition;
                avg /= (float)std::max(1, a->ar_num_nodes);
                if ((avg - s.pivot).length() > 2.5f)
                    initState();
            }

            auto input = App::GetInputEngine();
            const float throttle = std::max(0.f, std::min(1.f, input->getEventValue(EV_TRUCK_ACCELERATE)));
            const float brake    = std::max(0.f, std::min(1.f, input->getEventValue(EV_TRUCK_BRAKE)));
            const float steerR   = std::max(0.f, std::min(1.f, input->getEventValue(EV_TRUCK_STEER_RIGHT)));
            const float steerL   = std::max(0.f, std::min(1.f, input->getEventValue(EV_TRUCK_STEER_LEFT)));
            s.steer += ((steerR - steerL) - s.steer) * std::min(1.f, STEER_SMOOTH * dt);

            Vector3 f(std::sin(s.yaw), 0.f, std::cos(s.yaw));
            const float vf_old = s.vel.dotProduct(f);
            const float speedFactor = std::min(1.f, std::fabs(vf_old) / 6.f);
            const float highSpeed   = 1.f / (1.f + 0.02f * std::fabs(vf_old));
            const float dir = (vf_old >= 0.f) ? 1.f : -1.f;
            s.yaw -= STEER_SIGN * s.steer * STEER_RATE * speedFactor * highSpeed * dir * dt;

            f = Vector3(std::sin(s.yaw), 0.f, std::cos(s.yaw));
            const Vector3 r(std::cos(s.yaw), 0.f, -std::sin(s.yaw));

            float vf = s.vel.dotProduct(f);
            float vl = s.vel.dotProduct(r);

            if (throttle > 0.f)
            {
                if (vf >= -0.5f)
                    vf += ACCEL * throttle * (1.f - std::max(0.f, vf) / MAX_FWD_SPEED) * dt;
                else
                    vf += BRAKE * throttle * dt;
            }
            if (brake > 0.f)
            {
                if (vf > 0.5f)
                    vf = std::max(0.f, vf - BRAKE * brake * dt);
                else
                    vf = std::max(-MAX_REV_SPEED, vf - REVERSE_ACCEL * brake * dt);
            }
            vf -= vf * DRAG * dt;
            if (throttle == 0.f && brake == 0.f && std::fabs(vf) < 0.3f)
                vf = 0.f;

            vl *= std::exp(-GRIP * dt);
            s.vel = f * vf + r * vl;

            const float D = 1.5f;
            const float hXp = terrain->getHeightAt(s.pivot.x + D, s.pivot.z);
            const float hXm = terrain->getHeightAt(s.pivot.x - D, s.pivot.z);
            const float hZp = terrain->getHeightAt(s.pivot.x, s.pivot.z + D);
            const float hZm = terrain->getHeightAt(s.pivot.x, s.pivot.z - D);
            const float dhdx = (hXp - hXm) / (2.f * D);
            const float dhdz = (hZp - hZm) / (2.f * D);

            s.vel.x -= dhdx * 9.81f * SLOPE_FACTOR * dt;
            s.vel.z -= dhdz * 9.81f * SLOPE_FACTOR * dt;

            const float speed = s.vel.length();
            if (speed > MAX_FWD_SPEED * 1.2f)
                s.vel *= (MAX_FWD_SPEED * 1.2f / speed);

            s.pivot.x += s.vel.x * dt;
            s.pivot.z += s.vel.z * dt;
            const float yTarget = terrain->getHeightAt(s.pivot.x, s.pivot.z) + s.ride;
            s.pivot.y += (yTarget - s.pivot.y) * std::min(1.f, HEIGHT_SMOOTH * dt);

            Vector3 normal(-dhdx, 1.f, -dhdz);
            normal.normalise();
            const Quaternion tiltTarget = Vector3::UNIT_Y.getRotationTo(normal);
            s.tilt = Quaternion::Slerp(std::min(1.f, TILT_SMOOTH * dt), s.tilt, tiltTarget, true);

            const Quaternion rot = s.tilt * Quaternion(Radian(s.yaw), Vector3::UNIT_Y);
            const Vector3 nodeVel(s.vel.x, 0.f, s.vel.z);
            for (int i = 0; i < a->ar_num_nodes; i++)
            {
                a->ar_nodes[i].AbsPosition = s.pivot + rot * s.local[i];
                a->ar_nodes[i].RelPosition = a->ar_nodes[i].AbsPosition - a->ar_origin;
                a->ar_nodes[i].Velocity    = nodeVel;
                a->ar_nodes[i].Forces      = Vector3::ZERO;
            }
            a->ar_update_physics = true;
            a->UpdateBoundingBoxes();
        }
    } // ARCADE-BITTI
    for (int i = 0; i < 0; i++) // eskiden: i < m_physics_steps
