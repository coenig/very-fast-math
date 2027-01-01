//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2022 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file
#pragma once
#include "term.h"


namespace vfm {

class TermLogic :
   public Term
{
public:
   bool hasBooleanResult() const override;
   bool isTermLogic() const override;

   TermLogic(const std::vector<std::shared_ptr<Term>>& opds);
};

} // vfm