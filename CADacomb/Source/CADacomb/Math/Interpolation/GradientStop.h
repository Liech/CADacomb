#pragma once

namespace CADacomb::Interpolation
{
    // A value pinned to a position on the gradient axis.
    template<typename T>
    class GradientStop final
    {
      public:
        GradientStop();
        GradientStop(double position, const T& value);
        virtual ~GradientStop();

        double getPosition() const;
        void   setPosition(double position);

        const T& getValue() const;
        void     setValue(const T& value);

      private:
        double position;
        T      value;
    };

    template<typename T>
    GradientStop<T>::GradientStop()
      : position(0.0)
      , value()
    {
    }

    template<typename T>
    GradientStop<T>::GradientStop(double position, const T& value)
      : position(position)
      , value(value)
    {
    }

    template<typename T>
    GradientStop<T>::~GradientStop()
    {
    }

    template<typename T>
    double GradientStop<T>::getPosition() const
    {
        return position;
    }

    template<typename T>
    void GradientStop<T>::setPosition(double position)
    {
        this->position = position;
    }

    template<typename T>
    const T& GradientStop<T>::getValue() const
    {
        return value;
    }

    template<typename T>
    void GradientStop<T>::setValue(const T& value)
    {
        this->value = value;
    }
}