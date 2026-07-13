/******************************************************************************
 *                                                                            *
 * Copyright (C) 2020 Fondazione Istituto Italiano di Tecnologia (IIT)        *
 * All Rights Reserved.                                                       *
 *                                                                            *
 ******************************************************************************/

#include <memory>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>

#include <sdf/Element.hh>

#include <yarp/math/Math.h>
#include <yarp/os/Bottle.h>
#include <yarp/os/BufferedPort.h>
#include <yarp/os/LogStream.h>
#include <yarp/sig/Matrix.h>

namespace gz::sim::systems {

/******************************************************************************/
class ModelMover final :
        public System,
        public ISystemConfigure,
        public ISystemPreUpdate
{
public:
    /**************************************************************************/
    void Configure(const Entity& entity,
                   const std::shared_ptr<const sdf::Element>&,
                   EntityComponentManager& ecm,
                   EventManager&) override
    {
        model = Model(entity);
        if (!model.Valid(ecm))
        {
            yError() << "ModelMover must be attached to a model entity";
            return;
        }

        const gz::math::Pose3d startingPose = worldPose(entity, ecm);
        chessboardFrame = yarp::math::zeros(4, 4);
        const yarp::sig::Vector translation{startingPose.X(),
                                             startingPose.Y(),
                                             startingPose.Z(),
                                             1.0};
        const yarp::sig::Vector rpy{startingPose.Roll(),
                                     startingPose.Pitch(),
                                     startingPose.Yaw()};
        chessboardFrame.setSubmatrix(yarp::math::rpy2dcm(rpy), 0, 0);
        chessboardFrame.setCol(3, translation);

        const std::string modelName = model.Name(ecm);
        if (!inPort.open("/" + modelName + "/mover:i"))
        {
            yError() << "Unable to open ModelMover input port for" << modelName;
        }
        if (!outPort.open("/" + modelName + "/mover:o"))
        {
            yError() << "Unable to open ModelMover output port for" << modelName;
        }

        configured = true;
    }

    /**************************************************************************/
    void PreUpdate(const UpdateInfo&, EntityComponentManager& ecm) override
    {
        if (!configured)
        {
            return;
        }

        if (const auto* bottle = inPort.read(false))
        {
            if (bottle->size() >= 6)
            {
                const double x = bottle->get(0).asFloat64();
                const double y = bottle->get(1).asFloat64();
                const double z = bottle->get(2).asFloat64();
                const double roll = bottle->get(3).asFloat64();
                const double pitch = bottle->get(4).asFloat64();
                const double yaw = bottle->get(5).asFloat64();

                yarp::sig::Matrix relativeTransform = yarp::math::zeros(4, 4);
                relativeTransform.setSubmatrix(
                    yarp::math::rpy2dcm(yarp::sig::Vector{roll, pitch, yaw}),
                    0,
                    0);
                relativeTransform.setCol(3, yarp::sig::Vector{x, y, z, 1.0});

                const yarp::sig::Matrix worldTransform =
                    chessboardFrame * relativeTransform;
                const yarp::sig::Vector worldTranslation =
                    worldTransform.getCol(3);
                const yarp::sig::Vector worldRpy =
                    yarp::math::dcm2rpy(worldTransform);

                model.SetWorldPoseCmd(
                    ecm,
                    gz::math::Pose3d(worldTranslation[0],
                                     worldTranslation[1],
                                     worldTranslation[2],
                                     worldRpy[0],
                                     worldRpy[1],
                                     worldRpy[2]));
            }
        }

        if (outPort.getOutputCount() > 0)
        {
            yarp::os::Bottle& transform = outPort.prepare();
            transform.clear();
            transform.addList().read(chessboardFrame);
            outPort.write();
        }
    }

    /**************************************************************************/
    ~ModelMover() override
    {
        inPort.close();
        outPort.close();
    }

private:
    Model model{kNullEntity};
    yarp::os::BufferedPort<yarp::os::Bottle> inPort;
    yarp::os::BufferedPort<yarp::os::Bottle> outPort;
    yarp::sig::Matrix chessboardFrame;
    bool configured{false};
};

} // namespace gz::sim::systems

GZ_ADD_PLUGIN(gz::sim::systems::ModelMover,
              gz::sim::System,
              gz::sim::systems::ModelMover::ISystemConfigure,
              gz::sim::systems::ModelMover::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::ModelMover,
                    "gz::sim::systems::ModelMover")
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::ModelMover, "chessboard_interface")
GZ_ADD_PLUGIN_ALIAS(gz::sim::systems::ModelMover, "random_interface")
